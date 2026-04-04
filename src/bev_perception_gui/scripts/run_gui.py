#!/usr/bin/env python3
"""
Launch script for BEV perception PyQt GUI.
"""

import sys
import os

# Add package to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from bev_perception_qt.main_window import main

if __name__ == '__main__':
    main()
