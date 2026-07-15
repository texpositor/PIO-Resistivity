import pyvisa
import time
import math

# --- Configuration ---
V_START = 0.2  # 200 mV
V_END = 0.1    # 100 mV
TOTAL_TIME = 120  # 2 minutes in seconds
NUM_STEPS = 120  # Update every second. Adjust for smoother curve vs. less communication overhead.
CHANNEL = 2  # Use channel 1 or 2 (CH3 has fixed output)

# Connect to the power supply
rm = pyvisa.ResourceManager()

# Find the correct resource string for your device.
# Use `print(rm.list_resources())` to inspect available instruments.
preferred_resources = [
    'USB0::0xF4EC::0x1430::SPD3EGGX900960::INSTR',
    'ASRL1::INSTR',
]

available_resources = rm.list_resources()
resource_string = None
for candidate in preferred_resources:
    if candidate in available_resources:
        resource_string = candidate
        break

if resource_string is None:
    if available_resources:
        resource_string = available_resources[0]
    else:
        raise RuntimeError('No VISA resources were found. Connect the instrument and try again.')

print(f'Using VISA resource: {resource_string}')
psu = rm.open_resource(resource_string)

# The SPD series requires '\n' as a termination character [citation:14]
psu.write_termination = '\n'
psu.read_termination = '\n'

# --- Calculation ---
# Discharge formula: V(t) = V_final + (V_start - V_final) * exp(-t / tau)
# We need to find tau. For V(TOTAL_TIME) = V_END:
# V_END = V_END + (V_START - V_END) * exp(-TOTAL_TIME / tau)
# This simplifies to exp(-TOTAL_TIME / tau) = 0, which is an approximation.
# We'll use a time constant (tau) that makes the decay 99% complete by the end.
# 1% of the voltage range left: exp(-TOTAL_TIME / tau) = 0.01
tau = -TOTAL_TIME / math.log(0.01)

print(f"Starting exponential decay from {V_START*1000:.0f}mV to {V_END*1000:.0f}mV over {TOTAL_TIME}s...")

# Turn on the output for the specified channel
psu.write(f'OUTP CH{CHANNEL},ON')
time.sleep(0.1)  # Small delay for the instrument to process [citation:14]

# Loop to set the voltage
for step in range(NUM_STEPS + 1):
    # Calculate the elapsed time for this step
    t = (step / NUM_STEPS) * TOTAL_TIME
    
    # Calculate the target voltage using the exponential decay formula
    voltage = V_END + (V_START - V_END) * math.exp(-t / tau)
    
    # Set the voltage on the power supply
    # The SPD3303C expects: VOLTAGE <value>,CH<channel>
    psu.write(f'VOLTAGE {voltage:.3f},CH{CHANNEL}')
    
    # Print progress
    print(f"t={t:.1f}s, V={voltage*1000:.1f}mV")
    
    # Wait for the next step, but not after the last one
    if step < NUM_STEPS:
        time.sleep(TOTAL_TIME / NUM_STEPS)

print("Exponential decay sequence finished.")
# psu.write(f'OUTP CH{CHANNEL},OFF')
psu.close()