"""Random funny unique robot names: adjective-noun-<number>."""
from __future__ import annotations

import random

ADJECTIVES = [
    "sleepy", "grumpy", "sneaky", "wobbly", "rusty", "turbo", "fuzzy",
    "spicy", "lazy", "bouncy", "cosmic", "jittery", "salty", "shiny",
    "clingy", "vibrating",
]

NOUNS = [
    "teapot", "pickle", "badger", "waffle", "mushroom", "penguin",
    "kettle", "raccoon", "turnip", "beetle", "hammock", "dumpling",
    "avocado", "pelican", "crumpet", "noodle",
]


def robot_name(taken: list[str] | set[str]) -> str:
    taken = set(taken)
    for _ in range(1000):
        name = f"{random.choice(ADJECTIVES)}-{random.choice(NOUNS)}-{random.randint(10, 99)}"
        if name not in taken:
            return name
    i = 100
    while f"robot-{i}" in taken:
        i += 1
    return f"robot-{i}"
