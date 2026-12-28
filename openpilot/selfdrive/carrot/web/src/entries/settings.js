import { displaySetting, nordicDefault, plainTitle, quickSettings, subgroupLabel } from "../features/settings/nordic/display.js";
import { createNordicTuner } from "../features/settings/nordic/tuner.js";
import { installSettingsRuntimeFacade } from "../features/settings/index.js";

installSettingsRuntimeFacade(globalThis);

globalThis.CarrotNordicSettings = Object.freeze({ displaySetting, nordicDefault, plainTitle, quickSettings, subgroupLabel, createTuner: createNordicTuner });
