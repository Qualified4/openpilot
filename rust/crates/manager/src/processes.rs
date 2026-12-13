use crate::Error;
use openpilot_manager_catalog::{Descriptor, GpsPaths, Parameters, State};
use openpilot_process_supervision::{ManagedProcess, ProcessPolicy, ProcessState, StopOptions};

/// Catalog-order binding. A missing native implementation remains represented in
/// managerState and becomes an error if its predicate requests execution.
pub struct Entry {
    pub descriptor: Descriptor,
    pub process: Option<ManagedProcess>,
}
pub struct Processes {
    pub entries: Vec<Entry>,
}
impl Processes {
    pub fn prepare(&self) {
        for entry in &self.entries {
            if let Some(process) = &entry.process {
                process.prepare();
            }
        }
    }
    pub fn ensure(
        &mut self,
        state: State,
        params: &mut impl Parameters,
        paths: &mut impl GpsPaths,
        ignore: &[String],
    ) -> Result<(), Error> {
        openpilot_process_supervision::crash::flush();
        let mut running = Vec::new();
        for (index, entry) in self.entries.iter_mut().enumerate() {
            if let Some(process) = &mut entry.process {
                if process.name() != entry.descriptor.name {
                    return Err(Error::Contract("bound process does not match catalog name"));
                }
                process.policy = ProcessPolicy {
                    enabled: entry.descriptor.enabled,
                    sigkill: entry.descriptor.sigkill,
                    restart_if_crash: entry.descriptor.restart_if_crash,
                };
                if process.has_process() && process.exit_code()?.is_some() {
                    process.stop(StopOptions {
                        block: false,
                        ..StopOptions::default()
                    })?;
                }
            }
            let wanted = entry.descriptor.enabled
                && !ignore.iter().any(|name| name == entry.descriptor.name)
                && entry.descriptor.predicate.evaluate(state, params, paths)?;
            if wanted {
                if entry.descriptor.optional && entry.process.is_none() {
                    continue;
                }
                let process = entry
                    .process
                    .as_mut()
                    .ok_or_else(|| Error::Unavailable(entry.descriptor.name.into()))?;
                if entry.descriptor.restart_if_crash
                    && process.has_process()
                    && process.exit_code()?.is_some()
                {
                    process.restart()?;
                }
                running.push(index);
            } else if let Some(process) = &mut entry.process {
                process.stop(StopOptions {
                    block: false,
                    ..StopOptions::default()
                })?;
            }
        }
        for index in running {
            let entry = &mut self.entries[index];
            let process = entry
                .process
                .as_mut()
                .ok_or(Error::Contract("selected process missing"))?;
            if let Err(error) = process.start() {
                if !entry.descriptor.optional {
                    return Err(error.into());
                }
                eprintln!(
                    "optional process {} failed to start: {error}",
                    entry.descriptor.name
                );
                entry.process = None;
            }
        }
        Ok(())
    }
    pub fn stop(&mut self, block: bool) -> Result<(), Error> {
        for entry in &mut self.entries {
            if let Some(process) = &mut entry.process {
                process.stop(StopOptions {
                    block,
                    ..StopOptions::default()
                })?;
            }
        }
        Ok(())
    }

    pub fn stop_named(&mut self, name: &str) -> Result<(), Error> {
        let entry = self
            .entries
            .iter_mut()
            .find(|entry| entry.descriptor.name == name)
            .ok_or_else(|| Error::Unavailable(name.into()))?;
        if let Some(process) = &mut entry.process {
            process.stop(StopOptions {
                block: true,
                ..StopOptions::default()
            })?;
        }
        Ok(())
    }
    pub fn required_trial_processes(&self, ignore: &[String]) -> Vec<String> {
        self.entries
            .iter()
            .filter(|entry| {
                entry.descriptor.enabled
                    && crate::trial_health::CORE_TRIAL_PROCESSES.contains(&entry.descriptor.name)
                    && !ignore
                        .iter()
                        .any(|ignored| ignored == entry.descriptor.name)
            })
            .map(|entry| entry.descriptor.name.to_owned())
            .collect()
    }
    pub fn states(&mut self) -> Result<Vec<ProcessState>, Error> {
        self.entries
            .iter_mut()
            .map(|entry| match &mut entry.process {
                Some(process) => Ok(process.state()?),
                None => Ok(ProcessState {
                    name: entry.descriptor.name.into(),
                    pid: 0,
                    running: false,
                    should_be_running: false,
                    exit_code: 0,
                }),
            })
            .collect()
    }
}
