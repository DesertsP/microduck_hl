"""Feature tests for angular alias error around ground impacts.

No contact flags are used, only differences of local measurements.
"""

from .observe_fit import columns


def features(torch, z, kind):
    diff = z - torch.roll(z, 1, 1)
    j = [*range(3), *range(20, 25), *range(29, 34)]
    shock = diff[:, :, j]
    impulse = shock * torch.tensor([1.0, 1.0, 1.0] + [0.18] * 10, device=z.device)
    tr = z[:, :, 20:34]
    guess = (z[:, :, 34:48] - z[:, :, 6:20]) - 0.03 * tr
    position = diff[:, :, 6:20] - 0.01 * (2 * tr - diff[:, :, 20:34])
    v = tr[:, :, [0, 1, 2, 3, 4, 9, 10, 11, 12, 13]] * 0.2
    b, scale = columns(z, 1 if kind < 11 else 2)
    if kind == 3:
        aux = abs(impulse)
    elif kind == 4:
        aux = torch.cat([v.abs(), abs(impulse)], 2)
    elif kind == 5:
        aux = torch.roll(impulse, 1, 1)
    elif kind == 6:
        aux = position * 100
    elif kind == 7:
        aux = torch.cat([position * 80, (position * 80).abs()], 2)
    elif kind == 8:
        aux = torch.cat([guess.abs() * 10, torch.sign(guess)], 2)
    elif kind == 9:
        aux = torch.cat([torch.sign(v), torch.sign(impulse)], 2)
    elif kind == 10:
        aux = torch.cat([torch.roll(impulse, 2, 1), torch.roll(impulse, 1, 1)], 2)
    elif kind == 11:
        aux = torch.cat([torch.roll(impulse, 1, 1), position * 100], 2)
    elif kind == 12:
        aux = torch.cat([torch.roll(impulse, 1, 1), abs(impulse)], 2)
    elif kind == 13:
        aux = abs(impulse) * impulse
    elif kind == 14:
        aux = torch.cat([abs(impulse), position * 100], 2)
    elif kind == 15:
        aux = torch.cat([(position * 100).abs(), position * 100], 2)
    elif kind == 16:
        aux = torch.cat([v.abs(), torch.sign(v)], 2)
    else:
        raise ValueError(kind)
    return torch.cat([b, aux], 2), scale + [1.0] * aux.shape[2]
