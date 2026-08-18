import pygame
import sys
import heapq
import math
import time

# --- 1. KONFIGURASI SISTEM ---
CONFIG = {
    "scale": 20,
    "cols": 38,
    "rows": 12,
    "fps": 15,
    "margin_left": 60,
    "margin_top": 70,
    "info_height": 125
}

# KONFIGURASI WARNA
COLORS = {
    "bg": (255, 255, 255),
    "water": (173, 216, 230),
    "grid": (255, 255, 255),
    "header": (245, 245, 245),
    "text": (0, 0, 0),
    "start": (0, 0, 255),
    "api": (34, 139, 34),
    "obstacle": (200, 0, 0), 
    "scan": (255, 140, 0),
    "path": (128, 0, 128),
    "accent": (0, 102, 204),
    "ship": (0, 0, 255)
}

class SimulasiASVEmbungB:
    def __init__(self):
        pygame.init()
        self.width = (CONFIG["cols"] * CONFIG["scale"]) + CONFIG["margin_left"] + 30
        self.height = (CONFIG["rows"] * CONFIG["scale"]) + CONFIG["margin_top"] + CONFIG["info_height"]
        self.screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("MONITORING NAVIGASI ASV - STANDAR")
        self.clock = pygame.time.Clock()
        
        self.font_title = pygame.font.SysFont("Trebuchet MS", 18, bold=True)
        self.font_subtitle = pygame.font.SysFont("Arial", 12, bold=True)
        self.font_label = pygame.font.SysFont("Arial", 10, bold=True)
        self.font_legend = pygame.font.SysFont("Arial", 12, bold=False)
        self.font_data = pygame.font.SysFont("Consolas", 12)
        
        # Font untuk objek di dalam peta
        self.font_obj = pygame.font.SysFont("Arial", 9, bold=True)

        # Koordinat berdasarkan grid
        self.start_pos = (2, 12)
        self.api_target = (5, 25) 
        self.api_kecil = (6, 26)  
        self.obstacles = [(5, 22), (4, 22), (3, 22)] 
        
        # Koordinat Jalur Alternatif
        self.jalur_referensi = {
            "Jalur A": [(2,13), (2,14), (2,15), (2,16), (2,17), (2,18), (2,19), (2,20), (2,21), (2,22), (3,23), (4,24)],
            "Jalur B": [(3,12), (4,13), (5,14), (6,15), (6,16), (6,17), (6,18), (6,19), (6,20), (6,21), (6,22), (6,23), (6,24)],
            "Jalur C": [(3,12), (3,13), (3,14), (3,15), (3,16), (3,17), (3,18), (3,19), (3,20), (3,21), (4,21), (5,21), (6,21), (6,22), (6,23), (6,24)],
            "Jalur D": [(1,13), (1,14), (1,15), (1,16), (1,17), (1,18), (1,19), (1,20), (1,21), (1,22), (2,23), (3,24), (4,25)]
        }
        
        self.init_sim()

    def hitung_jarak(self, jalur):
        total = 0
        if len(jalur) < 2: return 0
        for i in range(1, len(jalur)):
            r1, c1 = jalur[i - 1]
            r2, c2 = jalur[i]
            total += math.hypot(r2 - r1, c2 - c1)
        return total

    def init_sim(self):
        self.grid_status = {}
        for jalur in self.jalur_referensi.values():
            for pos in jalur:
                self.grid_status[pos] = COLORS["scan"]
                
        self.step = 0
        self.start_time = time.time()
        self.finished = False
        self.final_time = 0
        path1 = self.a_star_algorithm(self.start_pos, self.api_target)
        path2 = self.a_star_algorithm(self.api_target, self.api_kecil)
        self.jalur = path1 + path2

    def a_star_algorithm(self, start, goal):
        open_list = []; heapq.heappush(open_list, (0, start))
        came_from = {}; g_score = {start: 0}
        while open_list:
            current = heapq.heappop(open_list)[1]
            if current == goal:
                path = []
                while current in came_from: path.append(current); current = came_from[current]
                return path[::-1]
            for dr, dc in [(-1,0), (1,0), (0,-1), (0,1), (-1,-1), (-1,1), (1,-1), (1,1)]:
                neighbor = (current[0]+dr, current[1]+dc)
                if 0 <= neighbor[0] < CONFIG["rows"] and 0 <= neighbor[1] < CONFIG["cols"] and neighbor not in self.obstacles:
                    tentative_g = g_score[current] + math.hypot(dr, dc)
                    if neighbor not in g_score or tentative_g < g_score[neighbor]:
                        came_from[neighbor] = current; g_score[neighbor] = tentative_g
                        heapq.heappush(open_list, (tentative_g + math.hypot(goal[0]-neighbor[0], goal[1]-neighbor[1]), neighbor))
        return []

    def draw_grid_system(self):
        self.screen.blit(self.font_title.render("Monitoring Navigasi Kapal Pemadam Kebakaran - Euclidean Distance Algoritma A Star", True, COLORS["accent"]), (CONFIG["margin_left"], 15))
        grid_x, grid_y = CONFIG["margin_left"], CONFIG["margin_top"]
        grid_w, grid_h = CONFIG["cols"] * CONFIG["scale"], CONFIG["rows"] * CONFIG["scale"]
        pygame.draw.line(self.screen, COLORS["accent"], (grid_x, grid_y - 25), (grid_x + grid_w, grid_y - 25), 3)
        pygame.draw.rect(self.screen, COLORS["accent"], (grid_x, grid_y, grid_w, grid_h), 2)
        
        for c in range(CONFIG["cols"]):
            self.screen.blit(self.font_label.render(str(c), True, COLORS["text"]), (grid_x + (c*CONFIG["scale"]) + 5, grid_y - 20))
        for r in range(CONFIG["rows"]):
            self.screen.blit(self.font_label.render(str(r), True, COLORS["text"]), (grid_x - 20, grid_y + (CONFIG["rows"]-1-r)*CONFIG["scale"] + 5))
            
        for r in range(CONFIG["rows"]):
            for c in range(CONFIG["cols"]):
                x = grid_x + (c * CONFIG["scale"])
                y = grid_y + (CONFIG["rows"] - 1 - r) * CONFIG["scale"]
                
                if (r, c) in self.obstacles:
                    col = COLORS["obstacle"]
                elif (r, c) in self.grid_status:
                    col = self.grid_status[(r, c)]
                else:
                    col = COLORS["water"] 
                
                pygame.draw.rect(self.screen, col, (x, y, CONFIG["scale"], CONFIG["scale"]))
                pygame.draw.rect(self.screen, COLORS["grid"], (x, y, CONFIG["scale"], CONFIG["scale"]), 1)

    def draw_labels(self):
        labels = [
            (self.start_pos, "Start"),
            ((4, 22), "Rintangan"),
            (self.api_target, "Api Besar"), 
            (self.api_kecil, "Api Kecil"),
            ((2, 18), "Jalur A"), 
            ((6, 18), "Jalur B"), 
            ((3, 15), "Jalur C"),
            ((1, 18), "Jalur D")
        ]
        
        for pos, text in labels:
            x = CONFIG["margin_left"] + (pos[1] * CONFIG["scale"])
            y = CONFIG["margin_top"] + (CONFIG["rows"] - 1 - pos[0]) * CONFIG["scale"]
            
            # Render teks utama menjadi Hitam
            text_surf = self.font_obj.render(text, True, (0, 0, 0))
            text_rect = text_surf.get_rect(center=(x + (CONFIG["scale"] // 2), y + (CONFIG["scale"] // 2)))
            
            # Render outline/bayangan menjadi Putih Terang
            shadow_surf = self.font_obj.render(text, True, (255, 255, 255))
            
            # Blit outline putih di 4 sisi teks agar super jelas & tidak "gelep"
            self.screen.blit(shadow_surf, (text_rect.x + 1, text_rect.y + 1))
            self.screen.blit(shadow_surf, (text_rect.x - 1, text_rect.y - 1))
            self.screen.blit(shadow_surf, (text_rect.x + 1, text_rect.y - 1))
            self.screen.blit(shadow_surf, (text_rect.x - 1, text_rect.y + 1))
            
            # Blit teks utama hitam di bagian paling atas
            self.screen.blit(text_surf, text_rect)

    def draw_dashboard(self, m_pos):
        base_y = self.height - 115
        box_h = 105  
        
        pygame.draw.rect(self.screen, COLORS["header"], (CONFIG["margin_left"] - 5, base_y - 5, 200, box_h))
        pygame.draw.rect(self.screen, COLORS["accent"], (CONFIG["margin_left"] - 5, base_y - 5, 200, box_h), 1)
        self.screen.blit(self.font_subtitle.render("LOKASI PENGUJIAN:", True, COLORS["accent"]), (CONFIG["margin_left"], base_y))
        
        self.screen.blit(self.font_data.render("Embung B Unila", True, COLORS["text"]), (CONFIG["margin_left"], base_y + 25))
        self.screen.blit(self.font_data.render("Dimensi: 37 x 11 grid", True, COLORS["text"]), (CONFIG["margin_left"], base_y + 45))
        
        leg_x = CONFIG["margin_left"] + 205
        leg_w = 150 
        pygame.draw.rect(self.screen, COLORS["header"], (leg_x, base_y - 5, leg_w, box_h))
        pygame.draw.rect(self.screen, COLORS["accent"], (leg_x, base_y - 5, leg_w, box_h), 1)
        self.screen.blit(self.font_subtitle.render("INFORMASI", True, COLORS["accent"]), (leg_x + 5, base_y))
        
        items = [("Kapal", COLORS["ship"]), ("Jalur Referensi", COLORS["scan"]), ("Rintangan", COLORS["obstacle"]), ("Jalur Final", COLORS["path"]), ("Target", COLORS["api"])]
        for i, (txt, col) in enumerate(items):
            pygame.draw.rect(self.screen, col, (leg_x + 10, base_y + 26 + (i*15), 12, 12)) 
            self.screen.blit(self.font_legend.render(txt, True, COLORS["text"]), (leg_x + 30, base_y + 24 + (i*15)))
        
        tracker_x = leg_x + leg_w + 10
        tracker_w = 260 
        tracker_rect = pygame.Rect(tracker_x, base_y - 5, tracker_w, box_h)
        pygame.draw.rect(self.screen, COLORS["header"], tracker_rect)
        pygame.draw.rect(self.screen, COLORS["accent"], tracker_rect, 1)
        
        if self.step > 0:
            idx = min(self.step - 1, len(self.jalur) - 1)
            pos_kapal = self.jalur[idx]
            jarak = self.hitung_jarak(self.jalur[:idx + 1])
        else:
            pos_kapal = self.start_pos
            jarak = 0
            
        mx, my = m_pos
        gx = max(0, min(CONFIG["cols"] - 1, (mx - CONFIG["margin_left"]) // CONFIG["scale"]))
        gy = max(0, min(CONFIG["rows"] - 1, (CONFIG["rows"] - 1) - ((my - CONFIG["margin_top"]) // CONFIG["scale"])))
        elapsed = (time.time() - self.start_time) if not self.finished else self.final_time
        
        self.screen.blit(self.font_subtitle.render("REAL-TIME TRACKER", True, COLORS["accent"]), (tracker_x + 5, base_y))
        self.screen.blit(self.font_data.render(f"Jarak  : {jarak:.1f} node | Wkt: {elapsed * 1000:.0f}ms", True, COLORS["text"]), (tracker_x + 5, base_y + 25))
        self.screen.blit(self.font_data.render(f"Grid   : ({pos_kapal[1]}, {pos_kapal[0]})", True, COLORS["text"]), (tracker_x + 5, base_y + 45))
        self.screen.blit(self.font_data.render(f"Mouse  : ({gx}, {gy})", True, COLORS["text"]), (tracker_x + 5, base_y + 65))
        
    def run(self):
        while True:
            self.screen.fill(COLORS["bg"])
            for event in pygame.event.get():
                if event.type == pygame.QUIT: pygame.quit(); sys.exit()
            
            if self.step < len(self.jalur):
                r, c = self.jalur[self.step]
                self.grid_status[(r, c)] = COLORS["path"]
                for dr, dc in [(-1,0), (1,0), (0,-1), (0,1)]:
                    nr, nc = r+dr, c+dc
                    if (nr == 7 and nc == 26) or (nr == 6 and nc == 27): continue
                    if (nr == 4 and nc == 23) or (nr == 5 and nc == 24) or (nr == 6 and nc == 25) or (nr == 5 and nc == 26): continue
                    if (nr, nc) not in self.grid_status and (nr, nc) not in self.obstacles:
                        self.grid_status[(nr, nc)] = COLORS["scan"]
                self.step += 1
            elif not self.finished:
                self.final_time = time.time() - self.start_time
                self.finished = True
            elif time.time() - self.start_time > self.final_time + 1.5:
                self.init_sim()

            self.draw_grid_system()

            for pos, col in [(self.start_pos, COLORS["start"]), (self.api_target, COLORS["api"]), (self.api_kecil, COLORS["api"])]:
                x = CONFIG["margin_left"] + (pos[1] * CONFIG["scale"])
                y = CONFIG["margin_top"] + (CONFIG["rows"] - 1 - pos[0]) * CONFIG["scale"]
                pygame.draw.rect(self.screen, col, (x, y, CONFIG["scale"], CONFIG["scale"]))

            self.draw_labels()

            if self.step > 0:
                current_pos = self.jalur[min(self.step - 1, len(self.jalur) - 1)]
                ship_x = CONFIG["margin_left"] + (current_pos[1] * CONFIG["scale"])
                ship_y = CONFIG["margin_top"] + (CONFIG["rows"] - 1 - current_pos[0]) * CONFIG["scale"]
                pygame.draw.rect(self.screen, COLORS["ship"], (ship_x + 2, ship_y + 2, CONFIG["scale"] - 4, CONFIG["scale"] - 4))

            self.draw_dashboard(pygame.mouse.get_pos())
            pygame.display.flip(); self.clock.tick(CONFIG["fps"])

if __name__ == "__main__":
    SimulasiASVEmbungB().run()
