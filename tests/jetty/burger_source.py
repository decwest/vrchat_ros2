"""Fetch only the hash-pinned ROBOTIS URDF for the optional wheel bench."""
import hashlib
from pathlib import Path
import sys
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "samples"))
from turtlebot3_burger import BASE, FILES, URDF


if __name__ == "__main__":
    with urlopen(BASE + "turtlebot3_description/" + URDF, timeout=45) as response:
        data = response.read(6000000)
    if hashlib.sha256(data).hexdigest() != FILES[URDF]:
        raise ValueError("Unexpected Burger URDF")
    with Path(sys.argv[1]).open("xb") as output:
        output.write(data)
