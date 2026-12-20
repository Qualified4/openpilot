import { installAssetUrlFacade } from "../shared/assets/asset_url.js";
import { installParamCommitFacade } from "../shared/params/facade.js";
import { installDialogFacade } from "../ui/components/dialog/facade.js";
import { installDiffTableFacade } from "../ui/components/diff_table/facade.js";
import { installToastFacade } from "../ui/components/feedback/facade.js";
import { installMenuFacade } from "../ui/components/menu/facade.js";
import { installNumericStepperFacade } from "../ui/components/numeric_stepper/facade.js";
import { installPopoverFacade } from "../ui/components/popover/facade.js";
import { installSegmentedControlFacade } from "../ui/components/segmented_control/facade.js";
import { installSettingRowFacade } from "../ui/components/setting_row/facade.js";
import { installStateSurfaceFacade } from "../ui/components/state_surface/facade.js";
import { installSettingsChoiceDialogFacade } from "../features/settings/choice_dialog.js";

const target = globalThis;
const documentRoot = target.document;

if (documentRoot.getElementById("carrotAssetManifest")) installAssetUrlFacade(documentRoot, target);
installDialogFacade(target, documentRoot);
installMenuFacade(target);
installPopoverFacade(target);
installToastFacade(target, { documentRoot });
installStateSurfaceFacade(target, { document: documentRoot });
installSegmentedControlFacade(target);
installNumericStepperFacade(target);
installParamCommitFacade(target);
installSettingRowFacade(target);
installDiffTableFacade(target);
installSettingsChoiceDialogFacade(target);


// Keep keyboard activation in editable fields. Pointer actions and native
// select/input editing keep their own event paths.
documentRoot.addEventListener("keydown", event => {
  if (event.target?.matches?.('input:not([type]), input:is([type="text"], [type="search"], [type="number"], [type="password"], [type="url"], [type="email"], [type="tel"]), textarea, select')) return;
  if (!event.target?.closest?.('button, a, summary, [role="button"], [role="tab"], [role="slider"], input')) return;
  if (event.key === "Enter" || event.key === " ") {
    if (event.target.closest("nav.topbar :is(#btnHome,#btnSetting,#btnLogs,#btnTools)") &&
        target.matchMedia("(width < 850px)").matches && ["home", "setting", "logs", "tools"].includes(documentRoot.body.dataset.page)) return;
    event.preventDefault();
    event.stopImmediatePropagation();
  }
}, true);
