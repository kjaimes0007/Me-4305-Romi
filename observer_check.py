
from ulab import numpy as np

# Final Design 2 observer matrices
Ao = np.array([
    [0.71653131057378927, -13.87683984740187, 0.017008121365572646],
    [0.017008121365572643, 0.013560052283621671, 0.00017951271806564129],
    [0, -272.88353362528176, 1],
])

Bo = np.array([
    [0.8248938862302736, 13.87683984740187],
    [0.008706366826183606, 0.98643994771637833],
    [0, 272.88353362528176],
])

Co = np.array([
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
])

Do = np.array([
    [0, 0],
    [0, 0],
    [0, 0],
])

# Same test values used in MATLAB
x_check = np.array([[1.0], [0.2], [-0.5]])
w_check = np.array([[2.0], [0.21]])

# Current observer output
y_check = np.dot(Co, x_check) + np.dot(Do, w_check)

# Next observer state
x_next_check = np.dot(Ao, x_check) + np.dot(Bo, w_check)

print("Current output y_check:")
print(y_check)

print("Next state x_next_check:")
print(x_next_check)

# Compare against MATLAB values
expected = [2.49658342082557,
            0.244195498136071,
            2.22883533625281]

passed = True

for i in range(3):
    difference = abs(float(x_next_check[i, 0]) - expected[i])
    print("State", i + 1, "difference:", difference)
    if difference > 0.001:
        passed = False

if passed:
    print("PASS: STM32 matches MATLAB")
else:
    print("FAIL: Check observer calculations")


