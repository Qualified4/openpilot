use crate::Error;
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Manifest {
    pub version: u32,
    pub model_sha256: String,
    pub model_bytes: u64,
    pub kernel_count: usize,
    pub buffers: Vec<Buffer>,
    pub patches: Vec<Patch>,
    pub arguments: Vec<View>,
    #[serde(default)]
    pub argument_values: Option<Vec<Expression>>,
    pub parameters: Vec<Parameter>,
    pub bindings: Vec<Binding>,
    pub input_table: Option<InputTable>,
    pub dispatcher: serde_json::Value,
}
#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Buffer {
    Allocation {
        bytes: u64,
        host: bool,
        cpu_access: bool,
        uncached: bool,
        initial: Blob,
    },
    Placeholder {
        tag: String,
        bytes: u64,
        elements: u64,
        host: bool,
        cpu_access: bool,
        uncached: bool,
        device: String,
    },
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Blob {
    pub offset: u64,
    pub bytes: u64,
    pub sha256: String,
}
#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct View {
    pub buffer: usize,
    pub offset: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Parameter {
    pub slot: usize,
    pub name: String,
    pub bytes: u64,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Binding {
    pub name: String,
    pub shape: Vec<u64>,
    pub bytes: u64,
    pub dtype: String,
    pub output: bool,
    pub alias: Option<usize>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct InputTable {
    pub argument: usize,
    pub entries: Vec<Input>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Input {
    pub slot: usize,
    pub offset: u64,
}
#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Expression {
    Constant {
        value: u64,
    },
    Binding {
        slot: usize,
        offset: u64,
        space: Space,
    },
    Address {
        view: View,
        space: Space,
    },
    Add {
        left: Box<Self>,
        right: Box<Self>,
    },
    Shr {
        left: Box<Self>,
        right: Box<Self>,
    },
    Shl {
        left: Box<Self>,
        right: Box<Self>,
    },
    Or {
        left: Box<Self>,
        right: Box<Self>,
    },
    And {
        left: Box<Self>,
        right: Box<Self>,
    },
    /// A per-GPU value tinygrad 9ae5c0bd binds at link time (an EXTERN scalar).
    Device {
        value: DeviceValue,
    },
}
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DeviceValue {
    /// `COMPUTE_TMPRING_SIZE.WAVES`: tinygrad's `scratch_waves`.
    ScratchWaves,
}
#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Space {
    Host,
    Device,
}
#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Patch {
    Blob {
        view: View,
        blob: Blob,
    },
    Word {
        view: View,
        bytes: u8,
        value: Expression,
    },
}
/// Inputs the worker feeds itself and keeps out of the shared host layout.
/// Upstream cb734f8 (Behavior Conditioning) modeld feeds `behavior_cond` = 1.0,
/// as carrot's generic_model_runtime.py does for the Python worker.
pub(crate) const CONSTANT_INPUTS: [(&str, f32); 1] = [("behavior_cond", 1.0)];

impl Expression {
    fn visit_bindings(&self, visit: &mut impl FnMut(usize)) {
        match self {
            Self::Binding { slot, .. } => visit(*slot),
            Self::Add { left, right }
            | Self::Shr { left, right }
            | Self::Shl { left, right }
            | Self::Or { left, right }
            | Self::And { left, right } => {
                left.visit_bindings(visit);
                right.visit_bindings(visit);
            }
            Self::Constant { .. } | Self::Address { .. } | Self::Device { .. } => {}
        }
    }
}

impl Manifest {
    /// Which binding slots the linked graph addresses (input table, argument
    /// values or link patches). A slot it never addresses is never read or
    /// written by the graph.
    pub fn referenced_bindings(&self) -> Vec<bool> {
        let mut referenced = vec![false; self.bindings.len()];
        let mut mark = |slot: usize| {
            if let Some(value) = referenced.get_mut(slot) {
                *value = true;
            }
        };
        for entry in self.input_table.iter().flat_map(|table| &table.entries) {
            mark(entry.slot);
        }
        for value in self.argument_values.iter().flatten() {
            value.visit_bindings(&mut mark);
        }
        for patch in &self.patches {
            if let Patch::Word { value, .. } = patch {
                value.visit_bindings(&mut mark);
            }
        }
        referenced
    }
    /// The constant inputs this descriptor declares, with their bytes.
    pub fn constant_inputs(&self) -> Vec<(&'static str, [u8; 4])> {
        CONSTANT_INPUTS
            .iter()
            .filter(|(name, _)| self.bindings.iter().any(|b| b.name == *name && !b.output))
            .map(|(name, value)| (*name, value.to_le_bytes()))
            .collect()
    }
    pub fn parse(bytes: &[u8]) -> Result<Self, Error> {
        if bytes.len() > 64 << 20 {
            return Err(Error::Contract("HCQ model manifest size limit"));
        }
        let result: Self = serde_json::from_slice(bytes)?;
        if ![1, 2].contains(&result.version)
            || result.model_bytes == 0
            || result.model_bytes > 4 << 30
            || result.kernel_count == 0
            || result.buffers.len() > 65536
            || result.patches.len() > 1_000_000
            || result.bindings.len() > 1024
        {
            return Err(Error::Contract("HCQ model manifest limits"));
        }
        let mut names = std::collections::HashSet::new();
        for (index, binding) in result.bindings.iter().enumerate() {
            let width = match binding.dtype.as_str() {
                "uint8" => 1,
                "float32" => 4,
                _ => return Err(Error::Contract("HCQ tensor dtype")),
            };
            let size = binding
                .shape
                .iter()
                .try_fold(width, |size: u64, dim| size.checked_mul(*dim));
            if size != Some(binding.bytes)
                || binding.bytes == 0
                || binding.bytes > 4 << 30
                || !names.insert(&binding.name)
            {
                return Err(Error::Contract("HCQ tensor shape or name"));
            }
            if CONSTANT_INPUTS
                .iter()
                .any(|(name, _)| *name == binding.name)
                && (binding.output
                    || binding.alias.is_some()
                    || binding.dtype != "float32"
                    || binding.shape != [1, 1])
            {
                return Err(Error::Contract("HCQ constant input layout"));
            }
            if let Some(alias) = binding.alias {
                if alias >= index
                    || !binding.output
                    || result.bindings[alias].bytes != binding.bytes
                    || result.bindings[alias].dtype != binding.dtype
                    || result.bindings[alias].output
                {
                    return Err(Error::Contract("HCQ recurrent alias mismatch"));
                }
                if CONSTANT_INPUTS
                    .iter()
                    .any(|(name, _)| *name == result.bindings[alias].name)
                {
                    return Err(Error::Contract("HCQ constant input layout"));
                }
            }
        }
        if (result.version == 1
            && (result.argument_values.is_some() || result.input_table.is_none()))
            || (result.version == 2
                && (result.argument_values.is_none()
                    || result.input_table.is_some()
                    || !result.arguments.is_empty()))
        {
            return Err(Error::Contract("HCQ descriptor version ABI mismatch"));
        }
        for entry in result.input_table.iter().flat_map(|table| &table.entries) {
            if result
                .bindings
                .get(entry.slot)
                .is_none_or(|b| entry.offset >= b.bytes)
            {
                return Err(Error::Contract("HCQ dynamic input range"));
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::Manifest;
    use crate::Error;

    fn manifest(extra: serde_json::Value) -> Result<Manifest, Error> {
        let mut bindings = vec![
            serde_json::json!({"name":"desire","shape":[8],"bytes":32,"dtype":"float32","output":false,"alias":null}),
            serde_json::json!({"name":"outputs","shape":[1,4],"bytes":16,"dtype":"float32","output":true,"alias":null}),
        ];
        if !extra.is_null() {
            bindings.push(extra);
        }
        let value = serde_json::json!({
            "version": 2, "model_sha256": "0".repeat(64), "model_bytes": 1, "kernel_count": 1,
            "buffers": [], "patches": [], "arguments": [], "argument_values": [],
            "parameters": [], "bindings": bindings, "input_table": null, "dispatcher": [],
        });
        Manifest::parse(&serde_json::to_vec(&value).unwrap())
    }

    #[test]
    fn a_model_without_behavior_cond_feeds_no_constant() {
        assert!(manifest(serde_json::Value::Null)
            .unwrap()
            .constant_inputs()
            .is_empty());
    }

    #[test]
    fn behavior_cond_is_fed_one_as_float32() {
        let bcm = manifest(serde_json::json!({"name":"behavior_cond","shape":[1,1],"bytes":4,"dtype":"float32","output":false,"alias":null})).unwrap();
        assert_eq!(
            bcm.constant_inputs(),
            vec![("behavior_cond", 1.0f32.to_le_bytes())]
        );
    }

    #[test]
    fn an_incompatible_behavior_cond_is_refused() {
        for binding in [
            serde_json::json!({"name":"behavior_cond","shape":[1,2],"bytes":8,"dtype":"float32","output":false,"alias":null}),
            serde_json::json!({"name":"behavior_cond","shape":[1,1],"bytes":1,"dtype":"uint8","output":false,"alias":null}),
            serde_json::json!({"name":"behavior_cond","shape":[1,1],"bytes":4,"dtype":"float32","output":true,"alias":null}),
        ] {
            let refused = manifest(binding).err().expect("refused");
            assert!(refused.to_string().contains("constant input"), "{refused}");
        }
    }

    #[test]
    fn an_output_aliasing_behavior_cond_is_refused() {
        // bindings: 0 desire, 1 outputs, 2 behavior_cond, 3 this alias.
        let value = |alias: u64| {
            let mut bindings = vec![
                serde_json::json!({"name":"desire","shape":[8],"bytes":32,"dtype":"float32","output":false,"alias":null}),
                serde_json::json!({"name":"outputs","shape":[1,4],"bytes":16,"dtype":"float32","output":true,"alias":null}),
                serde_json::json!({"name":"behavior_cond","shape":[1,1],"bytes":4,"dtype":"float32","output":false,"alias":null}),
                serde_json::json!({"name":"state_x","shape":[1,1],"bytes":4,"dtype":"float32","output":false,"alias":null}),
            ];
            bindings.push(serde_json::json!({"name":"next","shape":[1,1],"bytes":4,"dtype":"float32","output":true,"alias":alias}));
            serde_json::json!({
                "version": 2, "model_sha256": "0".repeat(64), "model_bytes": 1, "kernel_count": 1,
                "buffers": [], "patches": [], "arguments": [], "argument_values": [],
                "parameters": [], "bindings": bindings, "input_table": null, "dispatcher": [],
            })
        };
        let parse = |alias| Manifest::parse(&serde_json::to_vec(&value(alias)).unwrap());
        let refused = parse(2).err().expect("refused");
        assert!(refused.to_string().contains("constant input"), "{refused}");
        assert!(parse(3).is_ok());
    }

    /// Every packaged descriptor (BCM, Springbok, LS2 and the rest) links its
    /// recurrent outputs as their own slots, so each one runs with separate
    /// state buffers and the on-device commit.
    #[test]
    fn packaged_descriptors_link_every_recurrent_output() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../../device-inputs/usbgpu-models");
        let mut checked = 0;
        for entry in std::fs::read_dir(&root).unwrap() {
            let path = entry.unwrap().path().join("model.hcq.json");
            let manifest = Manifest::parse(&std::fs::read(&path).unwrap()).unwrap();
            let referenced = manifest.referenced_bindings();
            let recurrent = manifest
                .bindings
                .iter()
                .enumerate()
                .filter(|(_, binding)| binding.alias.is_some())
                .collect::<Vec<_>>();
            assert!(recurrent.len() >= 3, "{path:?}");
            for (index, binding) in recurrent {
                assert!(binding.name.starts_with("next_state_"), "{path:?}");
                assert!(referenced[index], "{path:?}: {} unlinked", binding.name);
                assert!(referenced[binding.alias.unwrap()], "{path:?}");
            }
            checked += 1;
        }
        assert_eq!(checked, 7);
    }
}
