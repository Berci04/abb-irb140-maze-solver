# Nyomtatásnál szigorúan 100%-os méretarány szükséges

from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import cm


# Legenerálja az A4-es labirintus PDF sablont a külső kerettel, belső falakkal,
# START/FINISH körökkel és a 11x11-es segédponthálóval.
def generate_maze_template(filename="11x11_labirintus_18mm.pdf"):
    # 1. Lapméret és alapvető rácsgeometria (11x11 pont, 18 mm cellaméret)
    c = canvas.Canvas(filename, pagesize=A4)
    page_width, page_height = A4

    rows = 11
    cols = 11
    spacing = 1.8 * cm
    dot_radius = 0.1 * cm

    grid_width = (cols - 1) * spacing
    grid_height = (rows - 1) * spacing

    # A 180x180 mm-es pálya középre igazítása az A4-es lapon
    start_x = (page_width - grid_width) / 2
    start_y = (page_height - grid_height) / 2

    # 2. Külső keret rajzolása a be- és kijárati nyílással
    border_thickness = 4
    c.setLineWidth(border_thickness)

    lines = [
        (start_x, start_y, start_x, start_y + grid_height),
        (start_x + grid_width, start_y, start_x + grid_width, start_y + grid_height),
        (start_x + spacing, start_y + grid_height, start_x + grid_width, start_y + grid_height),
        (start_x, start_y, start_x + grid_width - spacing, start_y)
    ]
    c.lines(lines)

    # 3. Belső falak definíciója (üres listával kézzel rajzolható üres ponthálós sablon készül)
    internal_walls = []

    c.setLineWidth(border_thickness)
    internal_lines = []
    for x1, y1, x2, y2 in internal_walls:
        px1 = start_x + x1 * spacing
        py1 = start_y + y1 * spacing
        px2 = start_x + x2 * spacing
        py2 = start_y + y2 * spacing
        internal_lines.append((px1, py1, px2, py2))

    c.lines(internal_lines)

    # 4. START és FINISH körök rajzolása 30 mm-re a külső faltól (r = 10 mm)
    c.setLineWidth(border_thickness)
    c.setFont("Helvetica-Bold", 14)

    circle_radius = 1 * cm

    start_circle_x = start_x + spacing / 2
    start_circle_y = start_y + grid_height + 3.0 * cm
    c.circle(start_circle_x, start_circle_y, circle_radius, fill=0, stroke=1)
    c.drawCentredString(start_circle_x, start_circle_y + circle_radius + 0.3 * cm, "START")

    finish_circle_x = start_x + grid_width - spacing / 2
    finish_circle_y = start_y - 3.0 * cm
    c.circle(finish_circle_x, finish_circle_y, circle_radius, fill=0, stroke=1)
    c.drawCentredString(finish_circle_x, finish_circle_y - circle_radius - 0.6 * cm, "FINISH")

    # 5. Középpont-jelölések és a 11x11-es segédpontháló kirajzolása
    c.setLineWidth(1)
    c.setFillColorRGB(0, 0, 0)

    c.circle(start_circle_x, start_circle_y, dot_radius, fill=1, stroke=0)
    c.circle(finish_circle_x, finish_circle_y, dot_radius, fill=1, stroke=0)

    for row in range(rows):
        for col in range(cols):
            x = start_x + col * spacing
            y = start_y + row * spacing
            c.circle(x, y, dot_radius, fill=1, stroke=0)

    # 6. Pályaazonosító kiírása és PDF mentése
    #c.setFont("Helvetica", 10)
    #c.drawString(cm, cm, "3")

    c.save()
    print(f"Sikeresen legenerálva: {filename}")


if __name__ == "__main__":
    generate_maze_template()
