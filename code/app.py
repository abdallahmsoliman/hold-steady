import sys

import balance
import cruise
from calcsheet.gui import launch

if __name__ == "__main__":
    sys.exit(launch("Hold Steady", balance.CALCULATORS + cruise.CALCULATORS,
                    tagline="Tune the controller here before you try it for real.", accent="#a3224a", side="#3d1020"))
