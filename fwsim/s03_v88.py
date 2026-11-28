"""Parameters fixed by the 2026-11-27 v4 proposal."""
NODES_PER_DECADE = 5       # §2 S3: a_i * 10**(k/5), plus T_i
NODE_RTOL = 1e-9           # §2 S3: ceiling and default coincidence
POPULATION = 24            # §1k: x_f plus 23 uniformly log-distributed candidates
GENERATIONS = 20           # §1k: every E runs all 480 candidates
T_W_HOURS = None           # §1m: scheduled hours declared before the run, no numeric default
W_FILE = 'sealed/W/W.json'
W_SHA_KEY = 'W_sha256'
