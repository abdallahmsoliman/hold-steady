import sys

import arabic  # noqa: F401  adds the Arabic words
import balance
import cruise
from calcsheet.gui import launch

CALCULATORS = balance.CALCULATORS + cruise.CALCULATORS

if __name__ == "__main__":
    sys.exit(launch("Hold Steady", CALCULATORS, tagline="Tune the controller here before you try it for real.", accent="#a3224a", side="#3d1020"))
