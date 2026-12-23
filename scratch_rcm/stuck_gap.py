import numpy as np
from nova2scots import config, tools
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
th = tools.threshold(cfg) + float(cfg.tasks.wax_layers.coop.tip_buffer)
for K, N in [([284,119,108],[324,102,110]), ([287,97,108],[330,134,114]), ([290,140,160],[331,121,117]),
             ([287,122,122],[321,101,106]), ([290,123,132],[315,101,104])]:
    K, N = np.array(K, float), np.array(N, float)
    print(K, N, "real", round(float(tools.gap_pairs(cfg, K, N)[0]), 1), "model", round(float(tools.gap_many(cfg, (K - N)[None])[0]), 1), "need", th)
