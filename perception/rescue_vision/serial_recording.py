"""Save a session of successfully written serial packets as original bytes."""

from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock
from uuid import uuid4


class SerialRecorder:
    def __init__(self):
        self._lock = Lock()
        self._directory = None
        self._path = None
        self._file = None
        self._filename = None
        self._frames = 0
        self._bytes = 0
        self._short_writes = 0
        self._write_exceptions = 0
        self._error = None

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()

    def start(self):
        with self._lock:
            if self._file is None:
                if self._directory is None:
                    self._directory = TemporaryDirectory(prefix="vision-serial-", ignore_cleanup_errors=True)
                path = Path(self._directory.name) / f"{uuid4().hex}.txt"
                output = path.open("xb", buffering=0)
                previous = self._path
                self._file, self._path = output, path
                self._filename = f"视觉发往主控_{datetime.now():%Y%m%d_%H%M%S}.txt"
                self._frames = self._bytes = self._short_writes = self._write_exceptions = 0
                self._error = None
                if previous is not None:
                    try:
                        previous.unlink(missing_ok=True)
                    except OSError:
                        # An in-progress download can still hold the file open.
                        pass
            return self._snapshot()

    def stop(self):
        with self._lock:
            self._finish()
            return self._snapshot()

    def snapshot(self):
        with self._lock:
            return self._snapshot()

    def _snapshot(self):
        ready = self._file is None and self._path is not None
        return {
            "recording": self._file is not None,
            "frames": self._frames,
            "short_writes": self._short_writes,
            "write_exceptions": self._write_exceptions,
            "write_errors": self._short_writes + self._write_exceptions,
            "download_url": f"/api/serial-recording/{self._path.stem}" if ready else None,
            "filename": self._filename if ready else None,
            "error": self._error,
        }

    def capture_write(self, write, packet):
        # Serialize start/stop with the actual write so each packet belongs to at most one session.
        with self._lock:
            try:
                written = write(packet)
            except Exception:
                if self._file is not None:
                    self._write_exceptions += 1
                raise
            if self._file is not None:
                if written == len(packet):
                    self._append(packet)
                else:
                    self._short_writes += 1
            return written

    def _append(self, packet):
        try:
            if self._file.write(packet) != len(packet):
                raise OSError("Incomplete recording write")
        except OSError:
            self._error = "记录文件写入失败，已结束记录。可下载此前完整保存的报文。"
            self._finish()
        else:
            self._frames += 1
            self._bytes += len(packet)

    def _finish(self):
        if self._file is not None:
            output, self._file = self._file, None
            try:
                output.close()
            except OSError:
                self._error = "记录文件关闭失败。可下载此前完整保存的报文。"

    def open_download(self, recording_id):
        with self._lock:
            if self._file is not None or self._path is None or self._path.stem != recording_id:
                raise FileNotFoundError(recording_id)
            return self._path.open("rb"), self._bytes, self._filename

    def close(self):
        with self._lock:
            self._finish()
            if self._directory is not None:
                self._directory.cleanup()
            self._path = None
