// Tools > test panel next to CCNC Debug: one-shot CAN-FD trials that write their own Params (cleared on reboot).
// Each select writes its value at once through the shared setParam; folding the panel turns every trial off.
function label(ko, en, zh) {
  const lang = (globalThis.document?.documentElement?.lang || 'en').toLowerCase();
  if (lang.startsWith('ko')) return ko;
  if (lang.startsWith('zh')) return zh;
  return en;
}
function directionOptions() {
  return [[0, label('끔', 'Off', '关闭')], [1, label('왼쪽', 'Left', '左')], [2, label('오른쪽', 'Right', '右')]];
}

export const TESTS = Object.freeze([
  Object.freeze({
    param: 'CanfdBlinkerMenuTest',
    get title() { return label('깜빡이 명령 테스트', 'Blinker command test', '转向灯指令测试'); },
    get note() { return label('자동주차 ECU를 멈추고 SPAS2 깜빡이 명령을 계속 보냅니다. 속도·기어 무관, 주행 중에도 동작하니 2인 1조로 시험하세요.',
      'Pauses the parking ECU and keeps sending the SPAS2 blinker command at any speed or gear; test with a second person.', '暂停泊车 ECU，并在任何车速或挡位持续发送 SPAS2 转向灯指令。请两人配合测试。'); },
    get options() { return directionOptions(); },
  }),
  Object.freeze({
    param: 'CanfdBvmView',
    get title() { return label('후측방 카메라 화면 시험', 'Blind-spot camera view test', '盲区摄像头画面测试'); },
    get note() { return label('깜빡이를 켜지 않고 계기판에 후측방 카메라 화면만 띄웁니다(0x400 화면 상태, 순정 프레임 뒤에 5 Hz). 표시 전용이며 P·D·R 모두 시험할 수 있습니다.',
      'Shows the blind-spot camera on the cluster without the blinker (0x400 view status, behind the stock frame at 5 Hz). Display only; works in P, D and R.', '无需开启转向灯即可在仪表盘上显示盲区画面（0x400 状态帧，在原厂帧后以 5 Hz 发送）。仅用于显示，可在 P、D、R 挡测试。'); },
    get options() { return directionOptions(); },
  }),
]);

// Values to write when the panel is folded: only the trials that are still on.
export function offValues(values) {
  return TESTS.filter(({ param }) => Number(values?.[param] || 0) !== 0).map(({ param }) => [param, 0]);
}

const panelTitle = () => label('깜빡이·카메라 시험', 'Blinker / camera tests', '转向灯与摄像头测试');

function updateLabels(root) {
  root.querySelector('summary').textContent = panelTitle();
  const help = root.querySelector('.ccnc-debug-body > p');
  if (!help) return;
  help.textContent = label('재부팅하면 모두 꺼집니다. 이 칸을 접으면 켜 둔 시험을 끕니다.',
    'All reset on reboot. Folding this panel turns them off.', '重启后所有测试均会关闭。收起本面板也会关闭正在运行的测试。');
  root.querySelectorAll('fieldset').forEach((field, index) => {
    const { title, note, options } = TESTS[index];
    field.querySelector('legend').textContent = title;
    field.querySelector('p').textContent = note;
    field.querySelectorAll('option').forEach((option, i) => { option.textContent = options[i][1]; });
  });
}

function render(root) {
  root.innerHTML = `<summary></summary><div class="ccnc-debug-body">
    <p class="ccnc-debug-note"></p>
    ${TESTS.map(({ param, options }) => `<fieldset><legend></legend>
      <p class="ccnc-debug-note"></p>
      <label>${param}<select data-test-param="${param}" disabled>${options.map(([value]) => `<option value="${value}"></option>`).join('')}</select></label>
    </fieldset>`).join('')}
    <output data-test-status role="status"></output></div>`;
  updateLabels(root);
}

function mount() {
  const stack = document.querySelector('#toolsGroupBodyGit .tool-sub');
  if (!stack) return;
  const root = document.createElement('details');
  root.className = 'section ccnc-debug';
  root.innerHTML = `<summary>${panelTitle()}</summary>`;
  stack.append(root);
  window.addEventListener('carrot:languagechange', () => updateLabels(root));
  const values = {};
  const status = text => { const out = root.querySelector('[data-test-status]'); if (out) out.textContent = text; };
  const write = async (param, value) => {
    await globalThis.setParam(param, value, { source: 'web_ui' });
    values[param] = value;
  };
  root.addEventListener('toggle', async () => {
    if (!root.open) {
      for (const [param, value] of offValues(values)) {
        try { await write(param, value); } catch (error) { console.warn('[blinker_test] off failed', param, error); }
      }
      return;
    }
    render(root);
    try {
      Object.assign(values, await globalThis.bulkGet(TESTS.map(({ param }) => param)));
      for (const select of root.querySelectorAll('[data-test-param]')) {
        select.value = String(Number(values[select.dataset.testParam] || 0));
        select.disabled = false;
      }
    } catch (error) {
      status(error?.message || String(error));
    }
  });
  root.addEventListener('change', async event => {
    const select = event.target.closest('[data-test-param]');
    if (!select) return;
    select.disabled = true;
    try {
      await write(select.dataset.testParam, Number(select.value));
      status(label('적용됨', 'Applied', '已应用'));
    } catch (error) {
      select.value = String(Number(values[select.dataset.testParam] || 0));
      status(error?.message || String(error));
    } finally {
      select.disabled = false;
    }
  });
}
if (typeof document !== 'undefined') {
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mount, { once: true });
  else mount();
}
