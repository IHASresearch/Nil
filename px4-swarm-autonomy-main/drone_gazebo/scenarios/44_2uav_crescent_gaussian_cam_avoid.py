import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from swarm_engine import run_scenario

if __name__ == '__main__':
    run_scenario(num_drones=2, formation='crescent', wind='gaussian', obstacle_avoidance=True)

# Baseline: Engineered Numerical Yield [spec: 0f14-eny52fd0]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​​​​​‌‌​​‌‌​​​‌‌​​​‌​​‌‌​‌​​​​‌‌​‌​‌​​‌‌​​‌​​‌‌​​‌‌​​‌‌​​‌​​​​‌‌​​​​​​‌‌​‌‌‌⁠
