
from PIL import Image, ImageDraw

# Load original restaurant map dimensions
img = Image.open("resto_bot/maps/restaurant.pgm")
img = img.convert("L")

# Start with everything white (allowed)
mask = Image.new("L", img.size, 255)
draw = ImageDraw.Draw(mask)

# Kitchen
draw.rectangle((0, 0, 90, 220), fill=0)

# Counter/bar:
draw.rectangle((90, 120, 120, 200), fill=0)

# Save mask
mask.save("resto_bot/maps/keepout_mask.pgm")

print("Keepout mask created!")
print("Dimensions:", mask.size)
print("Black = forbidden, White = allowed")
