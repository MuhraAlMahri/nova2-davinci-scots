# Task setups

New task setups built on the main project. Each setup is a folder with:

- a config overlay (`*.yaml`) holding only what differs from `config/params.yaml`, loaded with
  `config.load_setup("task_setups/<setup>/<file>.yaml")`;
- a check script or tests;
- a README.

The main tasks (T1 to T4) and `config/params.yaml` are unchanged by these setups.

| Setup | What it adds |
|---|---|
| [rcm/](rcm/) | Remote centre of motion: each shaft pivots about its skin port, and the SCOTS specification keeps its sideways translation at the port within 5 mm. |
| [rope/](rope/) | A clear silicone box with a black rope inside; both rope ends point up, and the gripper takes hold of one of them. |
