"""Run a program in a pseudo-terminal as an operator would (D-075): answer prompts by typing lines, act after markers."""
import os, pty, re, select, signal, time


def run(cmd, cwd, answers=(), actions=(), timeout=150.0):
    """answers: (name, regex, function(match) -> list of lines[, not before this time.monotonic()]); typed once each, 0.2 s apart;
    info[name] = host ns after the last line.
    actions: (name, marker regex, delay s, 'sigint'|'sigterm'|'sighup'|'ctrl_c'); done once, delay after the marker first appears;
    info[name] = host ns. Returns (exit code or 'timeout', output, info)."""
    info, seen = {}, {}
    pid, fd = pty.fork()
    if pid == 0:
        os.chdir(cwd); os.execvp(cmd[0], cmd)
    out, t_end, code = '', time.monotonic() + timeout, None
    while time.monotonic() < t_end:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            try: chunk = os.read(fd, 4096).decode(errors='replace')
            except OSError: break
            if not chunk: break
            out += chunk
        for ans in answers:
            name, rx, lines = ans[:3]
            if name in info or (len(ans) > 3 and time.monotonic() < ans[3]): continue
            m = re.search(rx, out)
            if m:
                for k, line in enumerate(lines(m)):
                    if k: time.sleep(0.2)
                    os.write(fd, (line + '\r').encode())
                info[name] = time.monotonic_ns()
        for name, marker, delay, what in actions:
            if name in info: continue
            if name not in seen and re.search(marker, out): seen[name] = time.monotonic()
            if name in seen and time.monotonic() >= seen[name] + delay:
                info[name] = time.monotonic_ns()
                if what == "noop": pass
                elif what == "ctrl_c": os.write(fd, b"\x03")
                else: os.kill(pid, {'sigint': signal.SIGINT, 'sigterm': signal.SIGTERM, 'sighup': signal.SIGHUP}[what])
        done, status = os.waitpid(pid, os.WNOHANG)
        if done:
            code = os.waitstatus_to_exitcode(status); break
    else:
        os.kill(pid, signal.SIGKILL); os.waitpid(pid, 0); code = 'timeout'
    if code is None:
        _, status = os.waitpid(pid, 0); code = os.waitstatus_to_exitcode(status)
    try:
        while True:
            chunk = os.read(fd, 4096)
            if not chunk: break
            out += chunk.decode(errors='replace')
    except OSError: pass
    os.close(fd)
    return code, out, info
