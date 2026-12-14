"""
twin_modules - World modules for the Go2 digital twin (course, maze, race).

Each module file builds one world into the twin's MuJoCo model and runs it.
twin_world.py chooses which ones are loaded (WORLD_MODULES) and switches between
them; go2_twin.py only talks to twin_world.py. common.py holds what they share.

Author: Emma L. D. Lieker, 2026-12-07, Version 1.0.0
"""
