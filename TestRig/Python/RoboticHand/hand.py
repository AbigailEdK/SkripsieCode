class Hand:
    def __init__(self, fingers):
        self.fingers = fingers

    def open(self):
        for finger in self.fingers:
            finger.open()

    def close(self):
        for finger in self.fingers:
            finger.close()