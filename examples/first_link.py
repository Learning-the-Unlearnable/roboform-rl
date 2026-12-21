import cadquery as cq

length = 350.0
width = 40.0
thickness = 20.0

link = cq.Workplane("XY").box(
    length,
    width,
    thickness
)

cq.exporters.export(link, "robot_link.step")

shape = link.val()

volume_mm3 = shape.Volume()
volume_m3 = volume_mm3 / 1e9

density = 2700.0  # kg/m³
mass = density * volume_m3

print(f"Valid geometry: {shape.isValid()}")
print(f"Volume: {volume_mm3:.2f} mm³")
print(f"Mass: {mass:.4f} kg")