class LidarProcessor:

    def __init__(self):

        self.free_threshold = 1.0

    def analyze_sector(self, sector):

        # En yakın engel mesafesi
        clearance = min(sector)

        # Boş alan ölçümlerinin sayısı
        free_count = 0

        for distance in sector:

            if distance > self.free_threshold:
                free_count += 1

        # Boş alan oranı
        free_space = free_count / len(sector)

        return clearance, free_space

    def process(self, distances):

        # LiDAR bölgeleri
        left = distances[60:121]
        front = distances[150:211]
        right = distances[240:301]

        # Bölgeleri analiz et
        left_data = self.analyze_sector(left)
        front_data = self.analyze_sector(front)
        right_data = self.analyze_sector(right)

        return left_data, front_data, right_data