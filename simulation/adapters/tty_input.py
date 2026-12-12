"""Provide a private terminal to the original nonblocking key reader."""
import os
import pty
import sys

master, slave = pty.openpty()
os.set_inheritable(master, True)
os.dup2(slave, 0)
os.close(slave)
os.execv(sys.argv[1], sys.argv[1:])
