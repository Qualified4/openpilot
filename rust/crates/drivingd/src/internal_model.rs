//! The selectable internal driving models (`InternalDrivingModel`).
//!
//! CD210 ships in the runtime bundle (`driving-models`); every other model is
//! a separate native catalog next to it. A model that fails to load keeps the
//! drive on CD210, and InternalDrivingModelStatus reports both ids.
use openpilot_model_runtime::catalog::Bundle;

#[derive(Debug, PartialEq, Eq)]
pub struct Model {
    /// Stable id written to InternalDrivingModelStatus and used by the web.
    pub id: &'static str,
    pub name: &'static str,
    /// Catalog directory next to `driving-models`.
    pub directory: &'static str,
}

pub const CD210: Model = Model {
    id: "cd210",
    name: "CD210",
    directory: "driving-models",
};

/// Param value -> model. Values not listed select CD210.
pub const MODELS: [Model; 4] = [
    CD210,
    // carrot-wip 1a307a02e, ONNX 350a47ea…: recurrent state inside the graph.
    Model {
        id: "cheddar",
        name: "Cheddar",
        directory: "driving-models-cheddar",
    },
    // commaai 62bf6fb07 (sunnypilot "Pop Model v2"): CD210's vision with
    // policy 05a58a51, combined with CD210's recipe (combine_split_model.py).
    Model {
        id: "popv2",
        name: "POPv2",
        directory: "driving-models-popv2",
    },
    // commaai #39636 (openpilot 1.0 Scarab, ONNX 586696c9…): recurrent state
    // inside the graph (same 7-input / 4-output / 2580-float contract as Cheddar).
    Model {
        id: "scarab",
        name: "Scarab",
        directory: "driving-models-scarab",
    },
];

/// POPv2's policy checkpoint, as it appears in the combined model metadata.
const POPV2_POLICY: &str = "05a58a51-e0e3-4e9b-8e27-e644685f2c50";

/// Scarab's model checkpoint prefix (PR #39636, ONNX sha256 586696c9…).
const SCARAB_CHECKPOINT: &str = "22843c35-4236-4971-bc3b-934fb0cddfc2";

#[must_use]
pub fn selected(value: i32) -> &'static Model {
    usize::try_from(value)
        .ok()
        .and_then(|index| MODELS.get(index))
        .unwrap_or(&MODELS[0])
}

/// The model of this drive, and why it does not run if it already failed. The manager clears
/// InternalDrivingModelStatus when a drive starts, so one that is there comes from a modeld
/// that ended in this drive: a choice made since then waits for the next drive, and what did
/// not load is not tried again.
#[must_use]
pub fn of_this_drive(choice: i32, status: Option<&[u8]>) -> (&'static Model, Option<String>) {
    let status: serde_json::Value = status
        .and_then(|bytes| serde_json::from_slice(bytes).ok())
        .unwrap_or_default();
    match MODELS.iter().find(|model| status["selected"] == model.id) {
        Some(model) => (model, status["error"].as_str().map(str::to_owned)),
        None => (selected(choice), None),
    }
}

/// The model a loaded bundle actually runs, from its contract and checkpoint.
#[must_use]
pub fn identify(bundle: &Bundle) -> &'static Model {
    if bundle
        .descriptor
        .metadata
        .model_checkpoint
        .contains(SCARAB_CHECKPOINT)
    {
        &MODELS[3]
    } else if bundle
        .descriptor
        .inputs
        .iter()
        .any(|input| input.name == "state_img_q")
    {
        &MODELS[1]
    } else if bundle
        .descriptor
        .metadata
        .model_checkpoint
        .contains(POPV2_POLICY)
    {
        &MODELS[2]
    } else {
        &MODELS[0]
    }
}

#[cfg(test)]
mod tests {
    use super::{identify, of_this_drive, selected, MODELS, POPV2_POLICY, SCARAB_CHECKPOINT};
    use openpilot_model_runtime::catalog::{
        Bundle, Descriptor, Dtype, Kind, Metadata, Nv12, TensorSpec,
    };
    use std::{collections::BTreeMap, path::PathBuf};

    fn dummy_bundle(checkpoint: &str, recurrent: bool) -> Bundle {
        let mut inputs = Vec::new();
        if recurrent {
            inputs.push(TensorSpec {
                name: "state_img_q".to_owned(),
                shape: vec![2, 5, 6, 128, 256],
                dtype: Dtype::Uint8,
            });
        }
        Bundle {
            directory: PathBuf::new(),
            backend: "qcom-cl".to_owned(),
            descriptor: Descriptor {
                version: 1,
                kind: Kind::Driving,
                camera: [1928, 1208],
                nv12: Nv12 {
                    stride: 2048,
                    y_height: 1216,
                    uv_height: 608,
                    bytes: 4_804_608,
                },
                metadata: Metadata {
                    model_checkpoint: checkpoint.to_owned(),
                    input_shapes: BTreeMap::new(),
                    output_shapes: BTreeMap::new(),
                    output_slices: BTreeMap::new(),
                },
                sources: BTreeMap::new(),
                inputs,
                outputs: Vec::new(),
            },
        }
    }

    #[test]
    fn a_choice_made_while_driving_waits_for_the_next_drive() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        let model = |choice| {
            let status = params.get("InternalDrivingModelStatus").unwrap();
            let (model, error) = of_this_drive(choice, status.as_deref());
            (model.id, error)
        };
        for (choice, status, again) in [
            (
                0,
                r#"{"selected":"cd210","running":"cd210","error":null}"#,
                None,
            ),
            (
                3,
                r#"{"selected":"scarab","running":"scarab","error":null}"#,
                None,
            ),
            (
                3,
                r#"{"selected":"scarab","running":"cd210","error":"load: x"}"#,
                Some("load: x".to_owned()),
            ),
        ] {
            let first = model(choice);
            assert_eq!(first, (MODELS[choice as usize].id, None));
            params
                .put("InternalDrivingModelStatus", status.as_bytes())
                .unwrap();
            assert_eq!(model(1), (first.0, again));
            // The manager, when the next drive starts.
            params
                .clear(openpilot_params::CLEAR_ON_ONROAD_TRANSITION)
                .unwrap();
            assert_eq!(model(1), ("cheddar", None));
        }
        params.put("InternalDrivingModelStatus", b"[").unwrap();
        assert_eq!(model(2), ("popv2", None));
    }

    #[test]
    fn param_values_map_to_models_and_unknown_values_to_cd210() {
        assert_eq!(selected(0).id, "cd210");
        assert_eq!(selected(1).id, "cheddar");
        assert_eq!(selected(2).id, "popv2");
        assert_eq!(selected(3).id, "scarab");
        assert_eq!(selected(3).directory, "driving-models-scarab");
        assert_eq!(selected(7).id, "cd210");
        assert_eq!(selected(-1).id, "cd210");
        assert_eq!(MODELS[0].directory, "driving-models");
    }

    #[test]
    fn identify_distinguishes_scarab_from_cheddar_popv2_and_cd210() {
        assert_eq!(identify(&dummy_bundle("cd210-ckpt", false)).id, "cd210");
        assert_eq!(identify(&dummy_bundle("cheddar-ckpt", true)).id, "cheddar");
        assert_eq!(identify(&dummy_bundle(POPV2_POLICY, false)).id, "popv2");
        assert_eq!(
            identify(&dummy_bundle(
                &format!("{SCARAB_CHECKPOINT}/40960/b387361f-2abe-4fd3-b341-2f920dcd4aea/1"),
                true
            ))
            .id,
            "scarab"
        );
    }
}
