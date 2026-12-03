import os
import sys
import time


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "live_map.txt"
    last = None
    while True:
        try:
            with open(path, "r", encoding="utf-8") as source:
                contents = source.read()
        except OSError:
            contents = "Waiting for the controller to write live_map.txt ...\n"
        if contents != last:
            os.system("cls" if os.name == "nt" else "clear")
            print(contents, end="")
            print("Refreshes automatically. Close this window when finished.")
            last = contents
        time.sleep(0.25)


if __name__ == "__main__":
    main()
