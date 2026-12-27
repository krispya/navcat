use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Warning,
    Error,
}

#[derive(Clone, Debug)]
pub struct Log {
    pub level: LogLevel,
    pub message: String,
}

/// Collects logs and timings while building a nav mesh.
#[derive(Clone, Debug, Default)]
pub struct BuildContext {
    pub logs: Vec<Log>,
    pub times: Vec<(&'static str, Duration)>,
}

impl BuildContext {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn info(&mut self, message: impl Into<String>) {
        self.log(LogLevel::Info, message.into());
    }

    pub fn warn(&mut self, message: impl Into<String>) {
        self.log(LogLevel::Warning, message.into());
    }

    pub fn error(&mut self, message: impl Into<String>) {
        self.log(LogLevel::Error, message.into());
    }

    fn log(&mut self, level: LogLevel, message: String) {
        self.logs.push(Log { level, message });
    }

    /// Runs `f` and records how long it took.
    pub fn time<R>(&mut self, name: &'static str, f: impl FnOnce(&mut Self) -> R) -> R {
        let start = Instant::now();
        let result = f(self);
        self.times.push((name, start.elapsed()));
        result
    }
}
