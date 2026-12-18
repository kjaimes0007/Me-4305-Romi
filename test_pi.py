from closedloop import PIController

pi = PIController(
    Kp=0.1875,
    Ki_s=0.075,
    Vmin=-8.651,
    Vmax=8.651
)

def check(name, error, initial, expected):

    pi.integral = initial
    voltage = pi.update(error, 0)

    passed = abs(pi.integral - expected) < 0.00001

    print(name)
    print("Voltage:", voltage)
    print("Integral:", pi.integral)
    print("Expected:", expected)
    print("PASS" if passed else "FAIL")
    print()

check("Unsaturated", 2, 0, 0.15)

check("Upper saturation", 10, 9, 9)

check("Lower saturation", -10, -9, -9)

check("Upper unwinding", -2, 10, 9.85)

check("Lower unwinding", 2, -10, -9.85)

pi.reset()

print("Reset:",
      "PASS" if pi.integral == 0 else "FAIL")
