#!/usr/bin/env python

import os
import rosgraph
import time
import argparse
import time

while rosgraph.is_master_online():
    time.sleep(1)

os.system("killall -9 xterm")