# CLAUDE.md

Hydraulic piston position control for lab ED118: RPi Zero 2W I/O server (`rpi/`), MATLAB/Simulink controller
(`matlab/`), Arduino UNO sensor sketch (`arduino/`). See `README.md` for the full system description.

## Rules

- **Language:** documentation, new code comments and commit messages are in **English**.
  The user communicates in Romanian.
- **No Claude/AI attribution** in commits or PRs (no `Co-Authored-By` trailers, no "generated with" lines).
- **No passwords or credentials** in the repository (write "password known to the team" instead).
- **Do not rewrite or reformat existing code** in `rpi/`, `matlab/` or `arduino/` unless explicitly asked.

## Raspberry Pi

- Address `192.168.1.101`, user `lab`, service `hidraulica.service`.
- Deploy: `scp rpi/hidraulica.py lab@192.168.1.101:~/hidraulica/`, then on the RPi
  `sudo systemctl restart hidraulica`.

## Controller

- Edit the controller only in `matlab/regulator.m`, then regenerate the model with `creeaza_model_hidraulica`
  (it copies `regulator.m` into the `Regulator` MATLAB Function block and overwrites `reglare_hidraulica.slx`).
