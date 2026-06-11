# TODO:
- If the base station doesn't receive a CMD packet for more than ~200ms, it
should command all robots to stop (velocity = 0). This is a safety requirement
in the SSL rules — the base station must be able to halt robots autonomously if
the laptop link drops.
