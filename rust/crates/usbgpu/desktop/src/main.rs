//! Offline worker for already-prepared ONNX tensors. No USB or device dependencies.
use anyhow::{Context, Result, bail, ensure};
use half::f16;
use ort::{
    ep::CUDA,
    session::Session,
    value::{DynValue, Outlet, Tensor, TensorElementType},
};
use serde::Serialize;
use std::{
    fs::OpenOptions,
    io::{self, Read, Seek, Write},
    time::Instant,
};

const LIMIT: usize = 128 * 1024 * 1024;

#[derive(Serialize)]
struct Port {
    name: String,
    shape: Vec<usize>,
    dtype: &'static str,
    bytes: usize,
}

fn tensor_bytes(shape: &[i64], width: usize, remaining: &mut usize) -> Result<usize> {
    let mut bytes = width;
    for &dim in shape {
        ensure!(dim > 0, "positive static dimensions required");
        bytes = bytes
            .checked_mul(usize::try_from(dim)?)
            .context("shape overflow")?;
    }
    *remaining = remaining
        .checked_sub(bytes)
        .context("tensor batch exceeds 128 MiB")?;
    Ok(bytes)
}

fn ports(nodes: &[Outlet]) -> Result<Vec<Port>> {
    ensure!(!nodes.is_empty(), "empty model interface");
    let mut remaining = LIMIT;
    nodes
        .iter()
        .map(|node| {
            let ty = node.dtype();
            let (dtype, width) = match ty.tensor_type() {
                Some(TensorElementType::Float32) => ("float32", 4usize),
                Some(TensorElementType::Float16) => ("float16", 2),
                Some(TensorElementType::Uint8) => ("uint8", 1),
                _ => bail!("unsupported tensor type for {}", node.name()),
            };
            let dims = ty.tensor_shape().context("missing tensor shape")?;
            let bytes = tensor_bytes(dims, width, &mut remaining)
                .with_context(|| format!("invalid tensor {}", node.name()))?;
            Ok(Port {
                name: node.name().into(),
                shape: dims.iter().map(|&d| d as usize).collect(),
                dtype,
                bytes,
            })
        })
        .collect()
}

fn tensor(port: &Port, bytes: &[u8]) -> Result<DynValue> {
    let shape = port.shape.as_slice();
    Ok(match port.dtype {
        "uint8" => Tensor::from_array((shape, bytes.to_vec()))?.into_dyn(),
        "float16" => {
            let data: Vec<_> = bytes
                .chunks_exact(2)
                .map(|v| f16::from_le_bytes([v[0], v[1]]))
                .collect();
            Tensor::from_array((shape, data))?.into_dyn()
        }
        "float32" => {
            let data: Vec<_> = bytes
                .chunks_exact(4)
                .map(|v| f32::from_le_bytes([v[0], v[1], v[2], v[3]]))
                .collect();
            Tensor::from_array((shape, data))?.into_dyn()
        }
        _ => bail!("invalid input type"),
    })
}

fn append_output(dest: &mut Vec<u8>, value: &DynValue, port: &Port) -> Result<()> {
    let start = dest.len();
    macro_rules! append {
        ($ty:ty) => {{
            let (shape, data) = value.try_extract_tensor::<$ty>()?;
            ensure!(
                shape
                    .iter()
                    .map(|&d| d as usize)
                    .eq(port.shape.iter().copied()),
                "output shape changed"
            );
            for &x in data {
                ensure!(f32::from(x).is_finite(), "non-finite output {}", port.name);
                dest.extend_from_slice(&x.to_le_bytes());
            }
        }};
    }
    match port.dtype {
        "uint8" => append!(u8),
        "float16" => append!(f16),
        "float32" => append!(f32),
        _ => bail!("invalid output type"),
    }
    ensure!(
        dest.len() - start == port.bytes,
        "output byte count changed"
    );
    Ok(())
}

fn run() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    ensure!(
        args.len() == 4,
        "expected ORT_LIBRARY MODEL SHARED_FILE cpu|cuda"
    );
    let mut control = io::stdout().lock();
    writeln!(control, r#"{{"progress":0,"stage":"starting"}}"#)?;
    let env = ort::init_from(&args[0])?.build()?;
    let mut builder = Session::builder(&env)?
        .with_intra_threads(2)
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    if args[3] == "cuda" {
        builder = builder
            .with_execution_providers([CUDA::default().build().error_on_failure()])
            .map_err(|e| anyhow::anyhow!("CUDA registration failed: {e}"))?;
    } else {
        ensure!(args[3] == "cpu", "unknown provider");
    }
    writeln!(control, r#"{{"progress":20,"stage":"load_model"}}"#)?;
    let mut session = builder.commit_from_file(&args[1])?;
    let inputs = ports(session.inputs())?;
    let outputs = ports(session.outputs())?;
    let mut packed = vec![0; inputs.iter().map(|p| p.bytes).sum()];
    let capacity = outputs.iter().map(|p| p.bytes).sum();
    let mut result = Vec::with_capacity(capacity);
    let mut shared = OpenOptions::new().read(true).write(true).open(&args[2])?;
    ensure!(shared.metadata()?.len() == 0, "expected empty scratch file");
    shared.set_len((packed.len() + capacity) as u64)?;
    writeln!(
        control,
        "{}",
        serde_json::json!({"stage":"ready","progress":92,"inputs":inputs,"outputs":outputs})
    )?;
    control.flush()?;
    let mut command = [0];
    let mut stdin = io::stdin().lock();
    let mut warmed = false;
    while stdin.read(&mut command)? != 0 {
        shared.rewind()?;
        match command[0] {
            b'q' => break,
            b'z' => {
                // All recurrent state belongs to the caller, as explicit ONNX inputs.
                packed.fill(0);
                result.clear();
                result.resize(capacity, 0);
                shared.write_all(&packed)?;
                shared.write_all(&result)?;
                writeln!(control, "1")?;
            }
            b'r' => {
                shared.read_exact(&mut packed)?;
                let mut bytes = packed.as_slice();
                let mut feed = Vec::with_capacity(inputs.len());
                for port in &inputs {
                    let (data, rest) = bytes.split_at(port.bytes);
                    feed.push((port.name.as_str(), tensor(port, data)?));
                    bytes = rest;
                }
                let start = Instant::now();
                let values = session.run(feed)?;
                let run_us = start.elapsed().as_micros();
                result.clear();
                for port in &outputs {
                    append_output(&mut result, &values[port.name.as_str()], port)?;
                }
                shared.write_all(&result)?;
                if !warmed {
                    writeln!(control, r#"{{"progress":100,"stage":"warmed"}}"#)?;
                    warmed = true;
                }
                writeln!(control, r#"{{"run_us":{run_us}}}"#)?;
            }
            _ => bail!("invalid model worker command"),
        }
        control.flush()?;
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    match run() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            println!("{}", serde_json::json!({"error":format!("{error:#}")}));
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scalar_and_array_share_one_budget() {
        let mut remaining = 16;
        assert_eq!(tensor_bytes(&[], 4, &mut remaining).unwrap(), 4);
        assert_eq!(tensor_bytes(&[2, 3], 2, &mut remaining).unwrap(), 12);
        assert!(tensor_bytes(&[1], 1, &mut remaining).is_err());
    }

    #[test]
    fn reject_dynamic_and_overflowing_shapes_before_allocation() {
        let mut remaining = LIMIT;
        for dims in [[1, -1], [0, 1], [i64::MAX, 2], [8192, 8192]] {
            assert!(tensor_bytes(&dims, 4, &mut remaining).is_err());
        }
        assert_eq!(remaining, LIMIT);
    }
}
