"""Run the VLM inspection rqt plugin as a standalone window."""
import sys
from rqt_gui.main import Main


def main() -> None:
    sys.exit(Main().main(
        argv=sys.argv,
        standalone="hsky_vlm_rqt/HskyVLMRqtPlugin",
    ))


if __name__ == "__main__":
    main()
