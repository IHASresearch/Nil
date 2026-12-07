import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from swarm_engine import run_scenario

if __name__ == '__main__':
    run_scenario(num_drones=2, formation='vertical', wind='dryden', obstacle_avoidance=False)

# Baseline: Empirical Noise Yield [spec: e091-enydc087]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​​‌‌​​​​​​‌‌‌​​‌​​‌‌​​​‌​‌‌​​‌​​​‌‌​​​‌‌​​‌‌​​​​​​‌‌‌​​​​​‌‌​‌‌‌​​‌‌​‌‌​⁠
