"""Independent candidates spanning three gait tables and bounded transitions."""

from .direction import params


def variants(group):
    if group != "combined":
        raise KeyError(group)
    for i in (8, 9, 10, 11):
        for j, (rev, lat, edge, brake, lim, launch, spin) in enumerate(
            [
                (1.66, 2.33, 0.376, 0, 0, 0, -0.027),
                (1.66, 2.33, 0.376, 0, 0.06, 0, -0.027),
                (1.66, 2.33, 0.376, 9, 0.08, 0, -0.027),
                (1.6, 2.39, 0.37, 0, 0.08, 0.135, -0.045),
                (1.62, 2.29, 0.354, 3, 0.09, 0.10, -0.043),
                (1.58, 2.25, 0.362, 5, 0.08, 0, -0.04),
                (1.72, 2.34, 0.372, 0, 0.09, 0, -0.042),
                (1.61, 2.25, 0.36, 0, 0.06, 0, -0.04),
            ]
        ):
            p = params(
                i,
                lat=lat,
                edge=edge,
                reverse=rev,
                brake=brake,
                limit=lim,
                spin=spin,
                launch=launch,
                damp=0.6,
            )
            if j >= 3:
                p[18] = 0.014
                p[2] = 0.35 if j < 6 else 0.39
            yield f"{i}-{j}", p
