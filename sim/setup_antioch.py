"""Generate the local Antioch manifest once per checkout."""

from pathlib import Path
from uuid import uuid4


def main():
    root = Path(__file__).resolve().parents[1]
    target = root / "antioch.yaml"
    template = (root / "antioch.example.yaml").read_text()
    try:
        with target.open("x") as file:
            file.write(template.replace("REPLACE-WITH-UNIQUE-ID", uuid4().hex[:12]))
    except FileExistsError:
        print(f"Keeping {target}")
    else:
        print(f"Created {target}")


if __name__ == "__main__":
    main()
