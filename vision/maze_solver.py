import cv2
import numpy as np
import os
import json
import time
from collections import deque

# --- KONFIGURÁCIÓ ---
USE_STATIC_IMAGE = False
STATIC_IMAGE_NAME = "kamera_felvetel.jpg"
SHOW_DEBUG_WINDOWS = False

CAMERA_INDEX = 1
CAMERA_WIDTH, CAMERA_HEIGHT = 1280, 720
ROWS, COLS = 10, 10
CELL_SIZE_MM = 18
ROTATE_90_CW = False
MAX_RETRIES = 3


# Kép készítése webkameráról DirectShow interfésszel és pufferürítéssel.
def capture_image_from_webcam(save_path, camera_index=1):

    # Kamera megnyitása DirectShow backenddel
    print(f"[INFO] Kamera inicializálása (index: {camera_index})...", flush=True)
    cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        print("[ERROR] Nem sikerült csatlakozni a kamerához.", flush=True)
        return False

    # HD felbontás beállítása
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)

    # Pufferürítés és várakozás az auto-expozíció beállására
    time.sleep(0.5)
    for _ in range(10):
        cap.read()
        time.sleep(0.05)

    # Végleges képkocka rögzítése és kamera felszabadítása
    ret, frame = cap.read()
    cap.release()

    # Sötét/hibás felvétel kiszűrése, majd ékezetbiztos mentés memóriapufferből
    if ret and frame is not None and frame.mean() > 5.0:
        is_ok, buf = cv2.imencode(".jpg", frame)
        if is_ok:
            buf.tofile(save_path)
            return True
    return False


# A 4 sarokpont sorbarendezése: bal-felső, jobb-felső, jobb-alsó, bal-alsó.
def order_points(pts):
    rect = np.zeros((4, 2), dtype="float32")
    s = pts.sum(axis=1)
    rect[0], rect[2] = pts[np.argmin(s)], pts[np.argmax(s)]
    diff = np.diff(pts, axis=1)
    rect[1], rect[3] = pts[np.argmin(diff)], pts[np.argmax(diff)]
    return rect


# 2D pontok átvetítése egy 3x3-as homográfia mátrixszal.
def project_points_homography(pts, M):
    pts_reshaped = np.asarray(pts, dtype=np.float32).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts_reshaped, M).reshape(-1, 2)


# Perspektivikus kifeszítés 4 sarokpont alapján fix méretű felülnézeti képpé.
def warp_image(image, pts, target_size):
    rect = order_points(pts)
    max_w, max_h = target_size
    dst = np.array([
        [0, 0],
        [max_w - 1, 0],
        [max_w - 1, max_h - 1],
        [0, max_h - 1]
    ], dtype="float32")
    M = cv2.getPerspectiveTransform(rect, dst)
    return cv2.warpPerspective(image, M, (max_w, max_h), flags=cv2.INTER_LINEAR)


# Teljes 4 lépcsős képfeldolgozási lánc: kivágás, papírkeresés, labirintus-keret és binarizálás.
def process_maze_pipeline(image_path, rotate_90_cw=False):
    if not os.path.exists(image_path):
        return None, None, None, None

    # Kép beolvasása ékezetes útvonalakhoz is biztonságos módon
    orig_img = cv2.imdecode(np.fromfile(image_path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if orig_img is None:
        return None, None, None, None

    if rotate_90_cw:
        orig_img = cv2.rotate(orig_img, cv2.ROTATE_90_CLOCKWISE)

    # 1. Kép középpontjának veszteségmentes kivágása (50%-os terület)
    h, w = orig_img.shape[:2]
    crop_y1, crop_y2 = int(h * 0.25), int(h * 0.75)
    crop_x1, crop_x2 = int(w * 0.25), int(w * 0.75)
    zoomed_img = orig_img[crop_y1:crop_y2, crop_x1:crop_x2]
    debug_zoom = zoomed_img.copy()

    # 2. Fehér A4-es papírlap detektálása (Otsu-küszöbözés + morfológiai zárás)
    gray = cv2.cvtColor(zoomed_img, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (9, 9), 0)
    _, paper_thresh = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15))
    closed_paper = cv2.morphologyEx(paper_thresh, cv2.MORPH_CLOSE, kernel_close)

    # Szélső kontúrok kizárása a fényes alumínium asztalszélek ellen
    h_cp, w_cp = closed_paper.shape
    border_margin = 5
    cv2.rectangle(closed_paper, (0, 0), (w_cp - 1, h_cp - 1), 0, thickness=border_margin)

    contours_paper, _ = cv2.findContours(closed_paper, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    margin = border_margin + 1
    valid_paper_contours = []
    for cnt in contours_paper:
        x, y, w, h = cv2.boundingRect(cnt)
        if x > margin and y > margin and (x + w) < (w_cp - margin) and (y + h) < (h_cp - margin):
            valid_paper_contours.append(cnt)

    candidate_contours = valid_paper_contours if valid_paper_contours else contours_paper
    if not candidate_contours:
        return debug_zoom, None, None, None

    # Legnagyobb papírkontúr kiválasztása és 4 sarokpont közelítése
    largest_paper_cnt = max(candidate_contours, key=cv2.contourArea)
    if cv2.contourArea(largest_paper_cnt) < (h_cp * w_cp * 0.05):
        return debug_zoom, None, None, None

    peri = cv2.arcLength(largest_paper_cnt, True)
    approx = cv2.approxPolyDP(largest_paper_cnt, 0.03 * peri, True)
    if len(approx) == 4:
        paper_corners = approx.reshape(4, 2).astype("float32")
    else:
        paper_corners = cv2.boxPoints(cv2.minAreaRect(largest_paper_cnt)).astype("float32")

    # Első homográfia (papír síkjába) és inverzének kiszámítása
    rect_paper = order_points(paper_corners)
    (tl, tr, br, bl) = rect_paper
    paper_w = max(int(np.linalg.norm(br - bl)), int(np.linalg.norm(tr - tl)))
    paper_h = max(int(np.linalg.norm(tr - br)), int(np.linalg.norm(tl - bl)))

    dst_paper = np.array([[0, 0], [paper_w - 1, 0], [paper_w - 1, paper_h - 1], [0, paper_h - 1]], dtype="float32")
    M_paper = cv2.getPerspectiveTransform(rect_paper, dst_paper)
    M_paper_inv = np.linalg.inv(M_paper)

    cv2.drawContours(debug_zoom, [np.int32(rect_paper)], -1, (0, 255, 0), 2)

    # 3. Labirintus falainak kiemelése 2%-os belső maszkkal és >20%-os kontúrszűréssel
    mx, my = paper_w * 0.02, paper_h * 0.02
    inner_paper_rect = np.array([[mx, my], [paper_w - mx, my], [paper_w - mx, paper_h - my], [mx, paper_h - my]], dtype="float32")
    inner_paper_zoom = project_points_homography(inner_paper_rect, M_paper_inv)

    paper_mask = np.zeros_like(gray)
    cv2.fillPoly(paper_mask, [np.int32(inner_paper_zoom)], 255)

    ink_thresh = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 15, 10)
    ink_thresh = cv2.bitwise_and(ink_thresh, paper_mask)
    closed_ink = cv2.morphologyEx(ink_thresh, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

    # Csak a papír méretének 20%-át meghaladó falak megtartása (START/FINISH körök kizárása)
    contours_maze, _ = cv2.findContours(closed_ink, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid_wall_pts_rect = []
    for c in contours_maze:
        pts_rect = project_points_homography(c.reshape(-1, 2), M_paper)
        x_min_c, y_min_c = pts_rect.min(axis=0)
        x_max_c, y_max_c = pts_rect.max(axis=0)
        if (x_max_c - x_min_c) > paper_w * 0.20 or (y_max_c - y_min_c) > paper_h * 0.20:
            valid_wall_pts_rect.append(pts_rect)

    if not valid_wall_pts_rect:
        return debug_zoom, debug_zoom.copy(), None, None

    # Labirintus sarkainak visszavetítése az eredeti felbontású kameraképre
    all_maze_pts_rect = np.vstack(valid_wall_pts_rect)
    x_min, y_min = all_maze_pts_rect.min(axis=0)
    x_max, y_max = all_maze_pts_rect.max(axis=0)

    maze_corners_rect = np.array([[x_min, y_min], [x_max, y_min], [x_max, y_max], [x_min, y_max]], dtype="float32")
    maze_corners_zoom = project_points_homography(maze_corners_rect, M_paper_inv)
    orig_maze_corners = maze_corners_zoom + np.array([crop_x1, crop_y1], dtype="float32")

    debug_paper = debug_zoom.copy()
    cv2.drawContours(debug_paper, [np.int32(maze_corners_zoom)], -1, (0, 0, 255), 2)

    # 4. Végső 600x600-as kifeszítés és adaptív binarizálás
    final_maze = warp_image(orig_img, orig_maze_corners, target_size=(600, 600))
    final_maze_gray = cv2.cvtColor(final_maze, cv2.COLOR_BGR2GRAY)
    final_maze_blur = cv2.GaussianBlur(final_maze_gray, (3, 3), 0)
    final_maze_thresh = cv2.adaptiveThreshold(final_maze_blur, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 25, 8)

    return debug_zoom, debug_paper, final_maze, final_maze_thresh


# Irányítatlan gráf felépítése a binarizált kép cellahatárainak ROI-vizsgálatával.
def build_maze_graph(thresh_img, rows=10, cols=10):

    # 1. Cellaméret, üres szomszédsági lista és ROI-sáv félszélessége (18%)
    h, w = thresh_img.shape[:2]
    cell_w, cell_h = w / cols, h / rows
    graph = {(r, c): [] for r in range(rows) for c in range(cols)}
    strip_w = max(4, int(cell_w * 0.18))

    # 2. Átjárhatóság ellenőrzése (szabad az út, ha a fehér falpixelek aránya < 4%)
    def is_passage_clear(y1, y2, x1, x2):
        roi = thresh_img[max(0, y1):min(h, y2), max(0, x1):min(w, x2)]
        return roi.size > 0 and cv2.countNonZero(roi) < max(12, int(roi.size * 0.04))

    # 3. Szomszédos cellák falainak vizsgálata a cellaélek középső 50%-án
    for r in range(rows):
        for c in range(cols):
            if c + 1 < cols:  # Vízszintes szomszéd (függőleges fal)
                x_mid = int((c + 1) * cell_w)
                y1, y2 = int((r + 0.25) * cell_h), int((r + 0.75) * cell_h)
                if is_passage_clear(y1, y2, x_mid - strip_w, x_mid + strip_w):
                    graph[(r, c)].append((r, c + 1))
                    graph[(r, c + 1)].append((r, c))

            if r + 1 < rows:  # Függőleges szomszéd (vízszintes fal)
                y_mid = int((r + 1) * cell_h)
                x1, x2 = int((c + 0.25) * cell_w), int((c + 0.75) * cell_w)
                if is_passage_clear(y_mid - strip_w, y_mid + strip_w, x1, x2):
                    graph[(r, c)].append((r + 1, c))
                    graph[(r + 1, c)].append((r, c))

    return graph


# Legrövidebb cellaútvonal keresése szélességi kereséssel (BFS).
def solve_maze_bfs(graph, start, goal):
    queue = deque([[start]])
    visited = {start}
    while queue:
        path = queue.popleft()
        curr = path[-1]
        if curr == goal:
            return path
        for neighbor in graph[curr]:
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append(list(path) + [neighbor])
    return None


# A 10x10-es cellarács, a start/cél pontok és a megoldási útvonal kirajzolása.
def draw_solution(maze_img, path, rows=10, cols=10):
    solution_img = maze_img.copy()
    h, w = solution_img.shape[:2]
    cell_w, cell_h = w / cols, h / rows

    # Segédrács kirajzolása
    for r in range(1, rows):
        cv2.line(solution_img, (0, int(r * cell_h)), (w, int(r * cell_h)), (255, 200, 0), 1)
    for c in range(1, cols):
        cv2.line(solution_img, (int(c * cell_w), 0), (int(c * cell_w), h), (255, 200, 0), 1)

    # Megoldási útvonal és start/cél jelölése
    points = [(int(c * cell_w + cell_w / 2), int(r * cell_h + cell_h / 2)) for (r, c) in path]
    for i in range(len(points) - 1):
        cv2.line(solution_img, points[i], points[i + 1], (0, 200, 0), 4)

    cv2.circle(solution_img, points[0], 8, (255, 0, 0), -1)   # Start
    cv2.circle(solution_img, points[-1], 8, (0, 0, 255), -1)  # Cél
    return solution_img


# Útvonal szűkítése töréspontokra, milliméteres origó-leképezés és JSON mentés.
def generate_relative_offsets_json(path, cell_size_mm=18, output_file="robot_path.json"):
    if not path or len(path) < 2:
        return []

    # 1. Töréspontok (irányváltások) kiválogatása
    corner_points = [path[0]]
    for i in range(1, len(path) - 1):
        prev_r, prev_c = path[i - 1]
        curr_r, curr_c = path[i]
        next_r, next_c = path[i + 1]
        if (curr_r - prev_r, curr_c - prev_c) != (next_r - curr_r, next_c - curr_c):
            corner_points.append(path[i])
    corner_points.append(path[-1])

    # 2. Relatív milliméteres eltolások számítása a kezdőcellához képest (Y-inverzióval)
    start_r, start_c = path[0]
    robot_commands = []
    for i in range(1, len(corner_points)):
        curr_r, curr_c = corner_points[i]
        robot_commands.append({
            "step": i,
            "offsetX": (curr_c - start_c) * cell_size_mm,
            "offsetY": (start_r - curr_r) * cell_size_mm
    })

    # 3. Eredmény mentése JSON fájlba
    with open(output_file, "w", encoding="utf-8") as f:
        json.dump(robot_commands, f, indent=4)
    return robot_commands


if __name__ == "__main__":
    # Fájlútvonalak feloldása és korábbi JSON törlése
    script_dir = os.path.dirname(os.path.abspath(__file__))
    image_path = os.path.join(script_dir, STATIC_IMAGE_NAME if USE_STATIC_IMAGE else "kamera_felvetel.jpg")
    json_path = os.path.join(script_dir, "robot_path.json")
    solution_img_path = os.path.join(script_dir, "utolso_megoldas.jpg")

    if os.path.exists(json_path):
        os.remove(json_path)

    start_cell = (0, 0) if ROTATE_90_CW else (ROWS - 1, 0)
    goal_cell = (ROWS - 1, COLS - 1) if ROTATE_90_CW else (0, COLS - 1)
    attempts = 1 if USE_STATIC_IMAGE else MAX_RETRIES
    success = False

    # Képfeldolgozási és útkeresési ciklus (élő módban legfeljebb MAX_RETRIES próbálkozással)
    for attempt in range(1, attempts + 1):
        if not USE_STATIC_IMAGE and not capture_image_from_webcam(image_path, CAMERA_INDEX):
            print(f"[WARNING] Sikertelen képkészítés ({attempt}/{attempts}).", flush=True)
            time.sleep(1.0)
            continue

        print(f"[INFO] Képfeldolgozás folyamatban ({attempt}/{attempts})...", flush=True)
        debug_zoom, debug_paper, final_maze, final_maze_thresh = process_maze_pipeline(image_path, ROTATE_90_CW)

        if final_maze_thresh is not None:
            graph = build_maze_graph(final_maze_thresh, ROWS, COLS)
            path = solve_maze_bfs(graph, start_cell, goal_cell)
        else:
            path = None

        solution_img = None
        if path:
            print(f"[SUCCESS] Útvonal megtalálva ({len(path)} mező): {path}", flush=True)
            generate_relative_offsets_json(path, CELL_SIZE_MM, json_path)
            solution_img = draw_solution(final_maze, path, ROWS, COLS)
            is_ok, buf = cv2.imencode(".jpg", solution_img)
            if is_ok:
                buf.tofile(solution_img_path)
            success = True
        else:
            print(f"[WARNING] Sikertelen detektálás vagy nincs érvényes útvonal ({attempt}/{attempts}).", flush=True)

        # Opcionális diagnosztikai ablakok megjelenítése
        if SHOW_DEBUG_WINDOWS:
            for title, img in [
                ("1. Zoomolt kep + Papir (zold)", debug_zoom),
                ("2. Papir (zold) es Labirintus (piros)", debug_paper),
                ("3. Kifeszitett Labirintus (Binaris)", final_maze_thresh),
                ("4. Megoldott Labirintus", solution_img),
            ]:
                if img is not None:
                    cv2.imshow(title, img)
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        if success:
            break
        if not USE_STATIC_IMAGE:
            time.sleep(1.0)

    if not success:
        print("[ERROR] A labirintus megoldása sikertelen.", flush=True)
        raise SystemExit(1)
