"""Check FMU metadata without loading native binaries or connecting to MQTT."""
import argparse
from pathlib import Path

from usv_simulator.fmu_runner import UsvFmuRunner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    args = parser.parse_args()
    try:
        description, refs = UsvFmuRunner.inspect_model(args.model)
    except Exception as exc:
        parser.error(str(exc))
    print(f"{description.modelName} | FMI 2.0 Co-Simulation | {len(refs)} Real variables")
    for variable in description.modelVariables:
        if variable.name in refs:
            print(variable.name, variable.causality, variable.unit or "—")


if __name__ == "__main__":
    main()
