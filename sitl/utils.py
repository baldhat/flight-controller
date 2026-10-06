

def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) // (in_max - in_min) + out_min

def pwmToAngular(command):
    return map_range(command, 1000, 2000, 200, 3700)