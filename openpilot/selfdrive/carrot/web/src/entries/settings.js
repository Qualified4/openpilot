import { displaySetting, nordicDefault, quickSettings, subgroupLabel } from "../features/settings/nordic/display.js";
import { createNordicTuner } from "../features/settings/nordic/tuner.js";
import { installSettingsRuntimeFacade } from "../features/settings/index.js";

installSettingsRuntimeFacade(globalThis);

globalThis.CarrotNordicSettings = Object.freeze({ displaySetting, nordicDefault, quickSettings, subgroupLabel, createTuner: createNordicTuner });
