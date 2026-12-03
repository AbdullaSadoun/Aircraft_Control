# Aircraft_Control
Aircraft Fly by wire Sim:

Aero 481 / MECH 6091 Project
This project aims to integrate and apply the concepts of flight dynamics and control learned throughout the course, providing hands-on experience in developing and validating flight control systems.

# Objectives
- Select an existing or original aircraft.
- Analyze the stability and handling qualities of this aircraft.
- Develop an automatic landing controller for the aircraft.
- Validate the controller through simulation.

# Exporting a Simulink model for review or AI debugging
Simulink `.slx` files are binary, so they can't be pasted into a chat, an issue or a pull request. The script `tools/export_model_for_review.m` turns a model into a readable summary that can.

It writes:
- **Configuration**: solver, step size, start and stop time, tolerances.
- **Blocks**: every block path (including inside subsystems and masks), its type and its dialog parameters (gains, transfer function coefficients, saturation limits and so on).
- **Connections**: every signal from source block and port to destination block and port, with signal names.
- **Unconnected ports**: listed separately, since they are a common cause of simulation errors.

## How to run it
In MATLAB, from the repository root:

```matlab
addpath('tools')
export_model_for_review('MyModel')              % model on the MATLAB path
export_model_for_review('models/MyModel.slx')   % or a path to the file
```

The files land in `exports/` as `MyModel_review.txt` and `MyModel_review.xml`. Options:

| Option | Values | Default |
|---|---|---|
| `'Format'` | `'txt'`, `'xml'` or `'both'` | `'both'` |
| `'OutputDir'` | any folder | `exports/` |
| `'MaxParamChars'` | maximum characters per parameter value | `300` |

## Sharing the output for debugging
1. Run the export on the model that misbehaves.
2. Attach or paste `exports/MyModel_review.txt` into the chat with your AI assistant, an issue, or a pull request. The text file is the easiest to read; the XML file is better for tools.
3. Describe the problem: the error message from the Diagnostic Viewer, which signal looks wrong, and what you expected.
4. Include any MATLAB scripts that define workspace variables the blocks use (for example gains set in an init script), since the export shows the variable names, not their values.
