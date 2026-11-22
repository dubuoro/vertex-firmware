"""Host model of the end-of-phase handshake between runPhase() and the flash task in
src/exp6/main.cpp (#62). Explores every interleaving of the two threads, one memory access per
step, and asks whether a flash operation can start after runPhase decided the task had settled.

Run: python -m unittest discover -s spikes/step-generation/tools -p "test_*.py"

Three protocols:
  old      runPhase: mode = NONE; wait until idle. The task sets idle = true when it reads NONE
           and idle = false after it has read a mode other than NONE.
  cleared  as old, but runPhase clears idle first. Fixes the stale-true flag but not a task that
           read NONE before the phase and is delayed.
  counter  the task counts its loop iterations before it reads the mode. runPhase writes NONE,
           takes the count and waits for it to grow by one: an iteration that began after the
           write reads NONE, and it begins only after the previous iteration, with its
           operation, has finished.
"""
import unittest

NONE, NVS = 0, 1
# Task program counters.
F_COUNT, F_READ, F_DECIDE, F_OP = range(4)


def successors(proto, s):
    """All states reachable in one step. s = (mode, idle, loops, f_pc, f_m, r_pc, r_l, op_after)."""
    mode, idle, loops, f_pc, f_m, r_pc, r_l, bug = s
    out = []
    # Task step.
    if f_pc == F_COUNT:
        out.append((mode, idle, loops + 1, F_READ, f_m, r_pc, r_l, bug))
    elif f_pc == F_READ:
        out.append((mode, idle, loops, F_DECIDE, mode, r_pc, r_l, bug))
    elif f_pc == F_DECIDE:
        if f_m == NONE:
            out.append((mode, True, loops, F_COUNT, f_m, r_pc, r_l, bug))  # idle, then delay
        else:
            out.append((mode, False, loops, F_OP, f_m, r_pc, r_l, bug))
    else:  # F_OP: one flash operation; a bug if runPhase has already returned
        out.append((mode, idle, loops, F_COUNT, f_m, r_pc, r_l, bug or r_pc == "done"))
    # runPhase step.
    if proto == "old":
        if r_pc == "r0":
            out.append((NONE, idle, loops, f_pc, f_m, "wait", r_l, bug))
        elif r_pc == "wait":
            out.append((mode, idle, loops, f_pc, f_m, "done" if idle else "wait", r_l, bug))
    elif proto == "cleared":
        if r_pc == "r0":
            out.append((mode, False, loops, f_pc, f_m, "r1", r_l, bug))
        elif r_pc == "r1":
            out.append((NONE, idle, loops, f_pc, f_m, "wait", r_l, bug))
        elif r_pc == "wait":
            out.append((mode, idle, loops, f_pc, f_m, "done" if idle else "wait", r_l, bug))
    else:  # counter
        if r_pc == "r0":
            out.append((NONE, idle, loops, f_pc, f_m, "r1", r_l, bug))
        elif r_pc == "r1":
            out.append((mode, idle, loops, f_pc, f_m, "wait", loops, bug))
        elif r_pc == "wait":
            out.append((mode, idle, loops, f_pc, f_m, "done" if loops >= r_l + 1 else "wait", r_l, bug))
    return out


def bugReachable(proto, start):
    seen, todo = {start}, [start]
    while todo:
        s = todo.pop()
        if s[7]:
            return True
        for n in successors(proto, s):
            # The task loops forever; a path that needs more than a few iterations of it is
            # equivalent to one with idle iterations removed, so those states are pruned, not
            # capped (a cap would make the wait of the counter protocol look stuck).
            if n[2] > 5:
                continue
            if n not in seen:
                seen.add(n)
                todo.append(n)
    return False


def doneReachable(proto, start):
    """True when runPhase can finish its wait; without it "no bug" would only mean "stuck"."""
    seen, todo = {start}, [start]
    while todo:
        s = todo.pop()
        if s[5] == "done":
            return True
        for n in successors(proto, s):
            if n[2] <= 5 and n not in seen:
                seen.add(n)
                todo.append(n)
    return False


def starts(idle, f_pc, f_m):
    return (NVS, idle, 0, f_pc, f_m, "r0", 0, False)


class FlashHandshakeTest(unittest.TestCase):
    def test_old_protocol_lets_an_operation_start_after_the_wait(self):
        # The task has read NVS and not yet cleared idle, which was still true from the idle
        # branch: the situation described in #62.
        self.assertTrue(bugReachable("old", starts(True, F_DECIDE, NVS)))

    def test_clearing_the_flag_is_not_enough_for_a_delayed_task(self):
        # A task that read NONE before the phase started and was descheduled since.
        self.assertTrue(bugReachable("cleared", starts(True, F_DECIDE, NONE)))

    def test_counter_protocol_has_no_late_operation(self):
        for idle in (True, False):
            for f_pc in (F_COUNT, F_READ, F_DECIDE, F_OP):
                for f_m in (NONE, NVS):
                    st = starts(idle, f_pc, f_m)
                    self.assertFalse(bugReachable("counter", st), f"idle {idle} pc {f_pc} m {f_m}")
                    self.assertTrue(doneReachable("counter", st), f"stuck: idle {idle} pc {f_pc} m {f_m}")


if __name__ == "__main__":
    unittest.main()
