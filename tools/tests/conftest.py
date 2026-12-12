# Make 'pemu' importable when pytest runs from the repository root or tools/.
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
