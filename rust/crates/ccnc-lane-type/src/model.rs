//! StripNet v4 (assets/lane_strip_v4.{onnx,json}) on tract, and strip_model.StripModel.decide4 / decide.
//!
//! Only the product contract is accepted: a 5-type v4 manifest (OUTPUTS_V4) whose sha256 matches the ONNX file. A
//! 4-type manifest (OUTPUTS_V4_4) and the replay switches HOLD_COLOR / HOLD_BY_FAMILY are not ported.

use serde::Deserialize;
use sha2::{Digest, Sha256};
use tract_onnx::prelude::*;

use crate::strip::{StripShape, DEFAULT_STRIP};

pub const TYPES_V4: [&str; 5] = ["dashed", "solid", "dbl_near", "dbl_far", "unknown"];
pub const COLORS_V4: [&str; 3] = ["white", "yellow", "blue"];

#[derive(Deserialize)]
struct Input {
    name: String,
    shape: Vec<usize>,
}

#[derive(Deserialize)]
struct Outputs {
    color: Vec<String>,
    #[serde(rename = "type")]
    kind: Vec<String>,
}

#[derive(Deserialize, Default)]
struct Strip {
    half_m: Option<f64>,
    cols: Option<usize>,
    rows: Option<usize>,
}

#[derive(Deserialize)]
struct Manifest {
    version: serde_json::Value,
    model_sha256: String,
    outputs: Outputs,
    #[serde(default)]
    mirror_right: bool,
    #[serde(default)]
    strip: Option<Strip>,
    input: Input,
    threshold: f64,
}

/// One side's decide4 result (the dict strip_model returns; `typeClass` etc. are the v4 extras).
#[derive(Clone, Debug, PartialEq)]
pub struct Decision {
    pub reason: &'static str,
    pub kind: &'static str,
    pub type_confidence: f64,
    pub type_candidate: &'static str,
    pub color: &'static str,
    pub color_confidence: f64,
    pub color_candidate: &'static str,
    pub type_class: &'static str,
    pub color_class: &'static str,
    pub double: bool,
    pub blue: bool,
    pub p_unknown: f64,
}

type Plan = std::sync::Arc<TypedRunnableModel>;

pub struct StripModel {
    pub name: String,
    pub version: serde_json::Value,
    pub sha256: String,
    pub mirror_right: bool,
    pub strip: StripShape,
    pub threshold: f64,
    plan: Plan,
    states: Option<[std::sync::Mutex<TypedSimpleState>; 2]>,
}

fn build_plan(data: &[u8], n: usize, strip: StripShape) -> anyhow::Result<Plan> {
    let mut model = tract_onnx::onnx().model_for_read(&mut &data[..])?;
    model.set_input_fact(0, f32::fact([n, 3, strip.rows, strip.cols]).into())?;
    let outputs: Vec<OutletId> = ["type", "color"]
        .iter()
        .map(|n| model.find_outlet_label(n))
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| anyhow::anyhow!("lane strip ONNX outputs type / color not found"))?;
    model.select_output_outlets(&outputs)?;
    Ok(model.into_optimized()?.into_runnable()?)
}

fn softmax(x: &[f32]) -> Vec<f64> {
    let max = x.iter().copied().fold(f32::NEG_INFINITY, f32::max) as f64;
    let e: Vec<f64> = x.iter().map(|&v| (v as f64 - max).exp()).collect();
    let sum = e.iter().fold(0., |a, b| a + b);
    e.iter().map(|v| v / sum).collect()
}

fn argmax(p: &[f64]) -> usize {
    let mut best = 0;
    for (i, &v) in p.iter().enumerate() {
        if v > p[best] {
            best = i;
        }
    }
    best
}

impl StripModel {
    pub fn load(manifest: &[u8], data: &[u8]) -> anyhow::Result<Self> {
        let name = "lane_strip_v4";
        let manifest: Manifest = serde_json::from_slice(manifest)?;
        let digest = format!("{:x}", Sha256::digest(data));
        if digest != manifest.model_sha256
            || manifest.outputs.color != COLORS_V4
            || manifest.outputs.kind != TYPES_V4
        {
            anyhow::bail!("lane strip model artifact contract mismatch");
        }
        let given = manifest.strip.unwrap_or_default();
        let strip = StripShape {
            half_m: given.half_m.unwrap_or(DEFAULT_STRIP.half_m),
            cols: given.cols.unwrap_or(DEFAULT_STRIP.cols),
            rows: given.rows.unwrap_or(DEFAULT_STRIP.rows),
        };
        if manifest.input.shape != [3, strip.rows, strip.cols] {
            anyhow::bail!(
                "lane strip manifest input shape {:?} does not match its strip",
                manifest.input.shape
            );
        }
        let _ = &manifest.input.name;
        let plan = build_plan(data, 1, strip)?;
        let states = if crate::tail::tract_state_reuse() {
            Some([
                std::sync::Mutex::new(plan.spawn()?),
                std::sync::Mutex::new(plan.spawn()?),
            ])
        } else {
            None
        };
        Ok(StripModel {
            name: name.into(),
            version: manifest.version,
            sha256: manifest.model_sha256,
            mirror_right: manifest.mirror_right,
            strip,
            threshold: manifest.threshold,
            plan,
            states,
        })
    }

    pub fn forward(&self, strip: &[f32]) -> anyhow::Result<(Vec<f32>, Vec<f32>)> {
        self.forward_side(0, strip)
    }

    /// `forward` for side 0 / 1 (with STRIPNET_TRACT_STATE=1 each side reuses its own tract state).
    pub fn forward_side(&self, side: usize, strip: &[f32]) -> anyhow::Result<(Vec<f32>, Vec<f32>)> {
        let (plan, states) = (&self.plan, &self.states);
        let input = Tensor::from_shape(&[1, 3, self.strip.rows, self.strip.cols], strip)?;
        let out = match states {
            Some(s) => s[side]
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .run(tvec!(input.into()))?,
            None => plan.run(tvec!(input.into()))?,
        };
        let flat = |i: usize| -> anyhow::Result<Vec<f32>> {
            Ok(out[i]
                .to_plain_array_view::<f32>()?
                .iter()
                .copied()
                .collect())
        };
        Ok((flat(0)?, flat(1)?))
    }

    /// strip_model.StripModel.decide4 for the 5-type head.
    pub fn decide4(&self, type_logits: &[f32], color_logits: &[f32]) -> Decision {
        decide4(self.threshold, type_logits, color_logits)
    }
}

pub fn decide4(threshold: f64, type_logits: &[f32], color_logits: &[f32]) -> Decision {
    let (pt, pc) = (softmax(type_logits), softmax(color_logits));
    let (t, c) = (argmax(&pt), argmax(&pc));
    let u = pt[4];
    let base = Decision {
        reason: "unknown",
        kind: "unknown",
        type_confidence: 0.,
        type_candidate: "unknown",
        color: "unknown",
        color_confidence: 0.,
        color_candidate: "unknown",
        type_class: TYPES_V4[t],
        color_class: COLORS_V4[c],
        double: t == 2 || t == 3,
        blue: c == 2,
        p_unknown: u,
    };
    if t == 4 {
        return base;
    }
    let dashed = 1f64.min((pt[0] + pt[2]) / (1. - u));
    let yellow = pc[1];
    // decide(): argmax of the two-class vectors (ties: the first), confident at >= threshold.
    let tp = [dashed, 1. - dashed];
    let cp = [1. - yellow, yellow];
    let (ti, ci) = (argmax(&tp), argmax(&cp));
    let (types, colors) = (["dashed", "solid"], ["white", "yellow"]);
    Decision {
        reason: "strip_model",
        kind: if tp[ti] >= threshold {
            types[ti]
        } else {
            "unknown"
        },
        type_confidence: tp[ti],
        type_candidate: types[ti],
        color: if cp[ci] >= threshold {
            colors[ci]
        } else {
            "unknown"
        },
        color_confidence: cp[ci],
        color_candidate: colors[ci],
        ..base
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_argmax_abstains() {
        let d = decide4(0.9, &[0., 0., 0., 0., 5.], &[0., 3., -1e4]);
        assert_eq!(d.reason, "unknown");
        assert_eq!(d.kind, "unknown");
        assert_eq!(d.type_class, "unknown");
        assert_eq!(d.color_class, "yellow");
    }

    #[test]
    fn dashed_yellow_passes() {
        let d = decide4(0.9, &[8., 0., 0., 0., 0.], &[0., 8., -1e4]);
        assert_eq!(
            (d.reason, d.kind, d.color),
            ("strip_model", "dashed", "yellow")
        );
        assert!(d.type_confidence > 0.99);
    }
}
