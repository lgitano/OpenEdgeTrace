"""
Application entry point for OpenEdgeTrace.
"""

import sys
from PySide6.QtWidgets import QApplication
from ui import MainWindow


def main() -> None:
    """Initialize the Qt application and display the main window."""
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

