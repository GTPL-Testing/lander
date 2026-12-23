//! Keeps a lost or stalled terminal from touching the flight loop.
//!
//! `println!` panics when standard output is gone (a dropped SSH session, a closed pipe) and blocks
//! while a terminal is stalled. Either would stop the 500 Hz loop in flight. `Console` puts a pipe in
//! front of standard output and standard error and passes the text on from other threads: when the
//! terminal cannot take it, text is lost and nothing else happens. This covers every crate that
//! prints. The MCAP log is written separately and keeps every diagnostic.

/// While it lives, printing cannot fail or block. Dropping it passes on what is left, for at most
/// half a second.
#[cfg(unix)]
pub struct Console {
    /// The real standard output and error, to put back.
    original: [std::os::fd::OwnedFd; 2],
    drained: std::sync::mpsc::Receiver<()>,
}

/// Elsewhere (development on Windows) printing is left as it is.
#[cfg(not(unix))]
pub struct Console;

#[cfg(unix)]
impl Console {
    /// Call before the main thread becomes real-time, so that the helper threads do not.
    pub fn start() -> std::io::Result<Self> {
        use std::fs::File;
        use std::io::{Read, Write};
        use std::os::fd::{AsFd, AsRawFd};
        use std::sync::mpsc::{channel, sync_channel};

        let original = [std::io::stdout().as_fd().try_clone_to_owned()?, std::io::stderr().as_fd().try_clone_to_owned()?];
        let mut terminal = File::from(original[0].try_clone()?);
        let (mut reader, writer) = std::io::pipe()?;
        // The reader never waits for the terminal, so the pipe never fills up.
        let (queue, queued) = sync_channel::<Vec<u8>>(256);
        let (done, drained) = channel();
        std::thread::Builder::new().name("console-in".into()).spawn(move || {
            let mut buffer = [0u8; 4096];
            while let Ok(n @ 1..) = reader.read(&mut buffer) {
                let _ = queue.try_send(buffer[..n].to_vec());
            }
        })?;
        std::thread::Builder::new().name("console-out".into()).spawn(move || {
            for text in queued {
                let _ = terminal.write_all(&text);
            }
            let _ = done.send(());
        })?;
        for target in [libc::STDOUT_FILENO, libc::STDERR_FILENO] {
            // SAFETY: both are open descriptors.
            if unsafe { libc::dup2(writer.as_raw_fd(), target) } < 0 {
                return Err(std::io::Error::last_os_error());
            }
        }
        Ok(Self { original, drained })
    }
}

#[cfg(unix)]
impl Drop for Console {
    fn drop(&mut self) {
        use std::io::Write;
        use std::os::fd::AsRawFd;
        let _ = std::io::stdout().flush();
        for (original, target) in self.original.iter().zip([libc::STDOUT_FILENO, libc::STDERR_FILENO]) {
            // SAFETY: both are open descriptors. This closes the last writing ends of the pipe.
            unsafe { libc::dup2(original.as_raw_fd(), target) };
        }
        let _ = self.drained.recv_timeout(std::time::Duration::from_millis(500));
    }
}

#[cfg(not(unix))]
impl Console {
    pub fn start() -> std::io::Result<Self> {
        Ok(Self)
    }
}
