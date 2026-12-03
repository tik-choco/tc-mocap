//! Inspect local graph metadata with CPU only; no camera or network access.
use mocap_inference_ort::{Provider, RuntimeConfig, runtime};
use ort::session::Session;
use ort::value::TensorRef;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let dylib = args.next().ok_or("usage: inspect_model DLL MODEL...")?;
    runtime::initialize(&RuntimeConfig {
        dylib: Some(dylib.into()),
        providers: vec![Provider::Cpu],
        forbid_cpu_fallback: false,
    })?;
    for model in args {
        let mut session = Session::builder()?.commit_from_file(model)?;
        for input in session.inputs() {
            println!("input {}: {:?}", input.name(), input.dtype());
        }
        for output in session.outputs() {
            println!("output {}: {:?}", output.name(), output.dtype());
        }
        let shape: Vec<usize> = session.inputs()[0]
            .dtype()
            .tensor_shape()
            .ok_or("not a tensor")?
            .iter()
            .map(|&d| if d < 0 { 1 } else { d as usize })
            .collect();
        let data = vec![0.0_f32; shape.iter().product()];
        let name = session.inputs()[0].name().to_owned();
        let outputs = session.run(
            ort::inputs![name.as_str() => TensorRef::from_array_view((shape, data.as_slice()))?],
        )?;
        for (name, value) in outputs.iter() {
            println!("actual {name}: {:?}", value.dtype());
        }
    }
    Ok(())
}
