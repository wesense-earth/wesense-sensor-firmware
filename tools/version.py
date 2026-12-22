"""Build flags naming this build: the commit time (orders updates) and its description."""
import subprocess


def git(*args):
    return subprocess.run(["git", *args], check=True, capture_output=True, text=True).stdout.strip()


print(f"-DFW_BUILD={git('log', '-1', '--format=%ct')}UL")
print(f"-DFW_VERSION=\\\"{git('describe', '--tags', '--always', '--dirty')}\\\"")
