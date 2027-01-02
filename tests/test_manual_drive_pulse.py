import threading
import unittest
from unittest.mock import patch
from drive_pulse import DrivePulse

class Timer:
    def __init__(self, duration, fn, args=()):
        self.fn=fn;self.args=args
    def start(self): pass
    def cancel(self): pass
    def fire(self): self.fn(*self.args)

class PulseTests(unittest.TestCase):
    def test_cancelled_agent_timer_cannot_stop_local_jog(self):
        lock=threading.RLock()
        commands=[]
        with patch("drive_pulse.threading.Timer",Timer):
            agent=DrivePulse(commands.append,lambda:commands.append("agent_stop"),5,lock=lock)
            manual=DrivePulse(commands.append,lambda:commands.append("manual_stop"),.35,lock=lock)
            agent.renew("F",4)
            stale=agent._timer
            with lock:
                agent.cancel()
                manual.renew("B",.35)
            stale.fire()
            self.assertEqual(commands,["F","B"])
            manual._timer.fire()
            self.assertEqual(commands,["F","B","manual_stop"])
            self.assertEqual(manual.deadline,0)
