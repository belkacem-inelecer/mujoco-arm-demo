"""Select the original mathematical controller for flange inspection."""
from shared.tasks.flange_inspection import run
from workspaces.mathematical.controllers.panda import control


def main():
    run(control)


if __name__ == "__main__":
    main()
