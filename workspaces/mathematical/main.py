"""Select the original mathematical controller for flange inspection."""
from shared.tasks.flange_inspection import run
from workspaces.mathematical.controllers.panda import DWELL, PERIOD, control


def main():
    run(control, DWELL, PERIOD)


if __name__ == "__main__":
    main()
