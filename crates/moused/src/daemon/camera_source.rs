//! Both backends feed the same bounded JPEG reader. A Pi CSI sensor needs
//! the libcamera pipeline. Its /dev/video0 is not a UVC MJPEG endpoint.
use std::process::{Child, Command, Stdio};
#[cfg(unix)]
use std::time::Duration;

pub(super) const RPICAM: &str = "rpicam";

pub(super) fn command(dev: &str) -> Command {
    let mut cmd = if dev == RPICAM {
        let mut cmd = Command::new("rpicam-vid");
        // Select the full-sensor 2x2 binned 16:9 readout (2304x1296 on IMX708) instead of
        // letting libcamera auto-pick the 1.5x center-cropped 1536x864 mode, and output
        // mod-16 16:9 (768x432) so wide-angle CSI lenses preserve their full FoV.
        cmd.args([
            "--nopreview",
            "--camera",
            "0",
            "--mode",
            "2304:1296:10:P",
            "--timeout",
            "0",
            "--width",
            "768",
            "--height",
            "432",
            "--framerate",
            "30",
            "--codec",
            "mjpeg",
            "--quality",
            "80",
            "--buffer-count",
            "3",
            "--denoise",
            "cdn_off",
            "--flush",
            "--verbose",
            "0",
            "--output",
            "-",
        ]);
        cmd
    } else {
        let mut cmd = Command::new("ffmpeg");
        cmd.args([
            "-hide_banner",
            "-loglevel",
            "error",
            "-fflags",
            "nobuffer",
            "-flags",
            "low_delay",
            "-f",
            "v4l2",
            "-input_format",
            "mjpeg",
            "-video_size",
            "640x480",
            "-framerate",
            "30",
            "-i",
            dev,
            "-f",
            "image2pipe",
            "-vcodec",
            "copy",
            "-",
        ]);
        cmd
    };
    // Send diagnostic output to the service log. An unread stderr pipe
    // can eventually block either producer even if stdout is draining.
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit());
    cmd
}

#[cfg(unix)]
pub(super) fn readable(pipe: &std::process::ChildStdout) -> std::io::Result<bool> {
    use std::os::fd::AsRawFd;
    let mut fd = libc::pollfd {
        fd: pipe.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: One initialized entry, with the pipe borrowed until poll returns.
    let rc = unsafe { libc::poll(&mut fd, 1, 100) };
    if rc < 0 {
        let err = std::io::Error::last_os_error();
        if err.kind() != std::io::ErrorKind::Interrupted {
            return Err(err);
        }
    }
    // EOF and hangup must reach read() too.
    Ok(rc > 0)
}

pub(super) fn stop(child: &mut Child) {
    #[cfg(unix)]
    if let Ok(None) = child.try_wait() {
        // SAFETY: The unreaped child is ours. Allow libcamera to release
        // the ISP before falling back to a forced stop.
        unsafe {
            libc::kill(child.id() as libc::pid_t, libc::SIGTERM);
        }
        let until = std::time::Instant::now() + Duration::from_millis(300);
        while std::time::Instant::now() < until {
            if let Ok(Some(_)) = child.try_wait() {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }
    let _ = child.kill();
    let _ = child.wait();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csi_and_uvc_use_distinct_sources_and_stream_to_stdout() {
        let csi = command(RPICAM);
        assert_eq!(csi.get_program(), "rpicam-vid");
        let args: Vec<_> = csi.get_args().map(|a| a.to_str().unwrap()).collect();
        for pair in [
            ["--mode", "2304:1296:10:P"],
            ["--width", "768"],
            ["--height", "432"],
            ["--timeout", "0"],
            ["--codec", "mjpeg"],
            ["--buffer-count", "3"],
            ["--denoise", "cdn_off"],
            ["--output", "-"],
            ["--framerate", "30"],
        ] {
            assert!(args.windows(2).any(|w| w == pair));
        }
        assert!(args.contains(&"--nopreview") && args.contains(&"--flush"));
        let usb = command("/dev/test camera");
        assert_eq!(usb.get_program(), "ffmpeg");
        let args: Vec<_> = usb.get_args().map(|a| a.to_str().unwrap()).collect();
        assert!(args.windows(2).any(|w| w == ["-i", "/dev/test camera"]));
        assert!(args.ends_with(&["-vcodec", "copy", "-"]));
    }

    #[cfg(unix)]
    #[test]
    fn a_producer_stalled_after_one_frame_releases_the_camera_on_standby() {
        use super::super::{CameraStream, run_camera_command};
        use std::sync::{Arc, atomic::AtomicBool};
        let camera = CameraStream::new(Some(RPICAM.to_owned()));
        let stop = Arc::new(AtomicBool::new(false));
        let inner = Arc::clone(&camera.inner);
        inner.0.lock().unwrap().worker_active = true;
        // Emit one synthetic frame, then hold stdout open without writing.
        let mut stub = Command::new("sh");
        stub.args(["-c", r"printf '\377\330\377\340\377\331'; exec sleep 8"])
            .stdout(Stdio::piped());
        let worker_stop = Arc::clone(&stop);
        let worker =
            std::thread::spawn(move || run_camera_command(stub, RPICAM, inner, worker_stop));
        let (seq, jpeg) = camera.grab(&stop).unwrap();
        assert_eq!(seq, 1);
        assert_eq!(jpeg.as_slice(), [255, 216, 255, 224, 255, 217]);
        camera.shutdown();
        assert!(!camera.is_active());
        worker.join().unwrap();
        assert!(camera.inner.0.lock().unwrap().latest.is_none());
        assert_eq!(camera.health().errors_total, 0);
    }

    #[cfg(unix)]
    #[test]
    fn missing_producer_reports_the_actual_program_without_a_device_path() {
        use super::super::{CameraStream, run_camera_command};
        use std::sync::{Arc, atomic::AtomicBool};
        let camera = CameraStream::new(Some(RPICAM.to_owned()));
        let mut cmd = command(RPICAM);
        cmd.env("PATH", "/nonexistent");
        run_camera_command(
            cmd,
            RPICAM,
            Arc::clone(&camera.inner),
            Arc::new(AtomicBool::new(false)),
        );
        let health = camera.health();
        assert_eq!(health.state, "error");
        assert!(health.last_error.unwrap().contains("rpicam-vid"));
    }
}
