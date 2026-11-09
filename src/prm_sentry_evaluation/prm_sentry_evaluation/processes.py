"""Only signal process groups this runner created; never pkill/reset global state."""
import os
import signal
import subprocess
import time


class OwnedProcess:
    def __init__(self, command, log_path, env, cwd):
        self.log = open(log_path, 'x')
        try:
            self.process = subprocess.Popen(command, cwd=cwd, env=env, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        except Exception:
            self.log.close(); raise
        self.pgid = self.process.pid
        self.forced = False

    def alive(self): return self.process.poll() is None

    def wait(self, seconds, interrupted=lambda: False, dependency=None):
        deadline = time.monotonic()+seconds
        while self.alive():
            if interrupted(): raise RuntimeError('Experiment interrupted')
            if dependency is not None and not dependency.alive(): raise RuntimeError('Required launch exited; inspect launch.log')
            if time.monotonic() > deadline: raise RuntimeError('Owned command exceeded its wall-time deadline')
            time.sleep(.05)
        return self.process.returncode

    def group_alive(self):
        try: os.killpg(self.pgid, 0); return True
        except ProcessLookupError: return False

    def close(self):
        for sig, timeout in ((signal.SIGINT, 12), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            if not self.group_alive(): break
            if sig != signal.SIGINT: self.forced = True
            try: os.killpg(self.pgid, sig)
            except ProcessLookupError: break
            deadline = time.monotonic()+timeout
            while self.group_alive() and time.monotonic() < deadline:
                self.process.poll(); time.sleep(.05)
        try: self.process.wait(timeout=1)
        except subprocess.TimeoutExpired: self.forced = True
        self.log.close()
        return dict(returncode=self.process.poll(), forced=self.forced, group_remaining=self.group_alive())
