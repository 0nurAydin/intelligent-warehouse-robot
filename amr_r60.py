"""Proje kökünde python amr_r60.py çalıştır. Eski dünya korunur."""
from pathlib import Path
import math
import re

LENGTH, WIDTH, RADIUS = 0.55, 0.45, 0.06
A, B = LENGTH/2 - RADIUS, WIDTH/2 - RADIUS
LIDAR_X = 0.2375
TURN_RADIUS = math.hypot(A, B) + RADIUS


def rotation_safe(distances, margin=0.05):
    """Yüksüz simülasyonda tek bir geçerli 360° taramayı değerlendir."""
    if distances is None or len(distances) != 360:
        return False
    for i, d in enumerate(distances):
        # Bu kapalı depoda her ışının bir duvar veya engel görmesini bekliyoruz.
        if not math.isfinite(d) or d <= 0:
            return False
        theta = math.radians(180 - i)
        x = LIDAR_X + d * math.cos(theta)
        y = d * math.sin(theta)
        if math.hypot(x, y) <= TURN_RADIUS + margin:
            return False
    return True


def deck_mesh():
    # Dört çeyrek yay, her yay 16 parçalı. Koordinatlar saat yönünün tersine.
    outline = []
    for k, (x, y) in enumerate([(A, B), (-A, B), (-A, -B), (A, -B)]):
        for j in range(17):
            t = (k+j/16)*math.pi/2
            outline.append((x+RADIUS*math.cos(t), y+RADIUS*math.sin(t)))
    n = len(outline)
    points = ',\n'.join(f'{x:.7f} {y:.7f} {z}' for z in (-0.016, 0.016)
                        for x,y in outline)
    faces = [list(reversed(range(n))), list(range(n, 2*n))]
    for i in range(n):
        j = (i+1)%n
        faces.append([i,j,j+n,i+n])
    indices = ',\n'.join(' '.join(map(str, f))+' -1' for f in faces)
    return ('IndexedFaceSet { coord Coordinate { point [\n'+points+
            '\n] } coordIndex [\n'+indices+'\n] }')


def collision():
    # Basit çarpışma modeli. Birleşim R60 sınırını izler. Silindirlerin
    # iç kısımları kutularla örtüştüğü için otomatik atalet yaklaşık kalır.
    parts = []
    def add(x, y, geometry):
        parts.append(f'Pose {{ translation {x:g} {y:g} 0.154 children [ {geometry} ] }}')
    add(0, 0, f'Box {{ size {2*A:g} {WIDTH} 0.032 }}')
    for sign in (-1, 1):
        add(sign*(A+RADIUS/2), 0, f'Box {{ size {RADIUS} {2*B:g} 0.032 }}')
        for side in (-1, 1):
            add(sign*A, side*B, f'Cylinder {{ radius {RADIUS} height 0.032 subdivision 64 }}')
    return '\n'.join(parts)


def replace_once(text, pattern, value):
    hits = list(re.finditer(pattern, text))
    if len(hits) != 1:
        raise ValueError('Beklenen AMR V1 alanı bulunamadı veya birden fazla: '+pattern)
    m = hits[0]
    return text[:m.start()] + value + text[m.end():]


def make_world(text):
    if not re.search(r'controller\s+"amr_lidar"', text) or not re.search(r'Lidar\s*\{', text):
        raise ValueError('amr_lidar dünyası ve Lidar sensörü gerekli.')
    # Sadece mevcut platforma ait iki Box değiştirilir. Diğer gövde parçaları korunur.
    deck = r'Box\s*\{\s*size\s+0\.55\s+0\.45\s+0\.032\s*\}'
    text = replace_once(text, r'geometry\s+'+deck, 'geometry '+deck_mesh())
    text = replace_once(text, r'Pose\s*\{\s*translation\s+0\s+0\s+0\.154\s+children\s*\[\s*'+deck+r'\s*\]\s*\}', collision())
    text, stripes = re.subn(r'size\s+0\.55\s+0\.0012\s+0\.009\b','size 0.43 0.0012 0.009',text)
    text, lights = re.subn(r'translation\s+0\.2741\s+(-?)0\.142\s+0\.15\b',r'translation 0.2741 \g<1>0.13 0.15',text)
    if stripes != 2 or lights != 2:
        raise ValueError('Yan şerit veya ışık geometrisi farklı. Çıktı oluşturulmadı.')
    return replace_once(text,r'name\s+"AMR V1"', 'name "AMR R60"')


if __name__ == '__main__':
    folder = Path(__file__).resolve().parent / 'webots' / 'worlds'
    src = folder / 'amr_lidar.wbt'
    dst = folder / 'amr_lidar_r60.wbt'
    result = make_world(src.read_text(encoding='utf-8-sig'))
    if dst.exists() and dst.read_text(encoding='utf-8') != result:
        raise SystemExit('Hedef dosya zaten var. Üzerine yazılmadı.')
    if not dst.exists():
        dst.write_text(result, encoding='utf-8')
    print(dst)
    print(f'Dönüş yarıçapı {TURN_RADIUS:.4f} m | 5 cm payla {TURN_RADIUS+.05:.4f} m')
