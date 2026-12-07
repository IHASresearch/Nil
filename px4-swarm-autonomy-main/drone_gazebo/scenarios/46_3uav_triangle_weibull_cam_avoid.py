import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from swarm_engine import run_scenario

if __name__ == '__main__':
    run_scenario(num_drones=3, formation='triangle', wind='weibull', obstacle_avoidance=True)

# Baseline: Established Nominal Yield [spec: f967-enye0a0e]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌‌​​​‌‌‌​​‌​​‌‌​‌‌​​​‌‌​‌‌‌​‌‌​​‌​‌​​‌‌​​​​​‌‌​​​​‌​​‌‌​​​​​‌‌​​‌​‌​​‌‌​‌‌​⁠
