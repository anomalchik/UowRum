"""Exposure of photographs on the phone; its Java class needs nothing of Android."""
import subprocess
import sys
import tempfile
from pathlib import Path

root=Path(__file__).parent.parent
javac=Path(sys.argv[1])
with tempfile.TemporaryDirectory() as out:
    subprocess.run([javac,"-encoding","UTF-8","-d",out,root/"apps/android/java/org/uowrum/app/Shutter.java",root/"tests/ShutterTest.java"],check=True)
    subprocess.run([javac.with_name(javac.name.replace("javac","java")),"-cp",out,"org.uowrum.app.ShutterTest"],check=True)
