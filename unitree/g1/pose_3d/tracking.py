"""Associate visible shoulders and retain unambiguous tracks across short gaps."""

from math import dist

TRACK_MEMORY_S = 1.5
SINGLE_RECOVERY_S = 5.0
MAX_DISTANCE = 0.10    # Shoulder midpoint displacement in normalized image coordinates.
MATCH_MARGIN = 0.025


def unique_nearest(candidates):
    ranked = sorted(candidates)
    if not ranked or (len(ranked) > 1 and ranked[1][0] - ranked[0][0] < MATCH_MARGIN):
        return None
    return ranked[0][1]


class PersonTracks:
    def __init__(self):
        self.next_id = 1
        self.last_seen = {}  # track ID -> (shoulder midpoint, capture time)
        self.single_reference = None  # Last isolated subject: ID, time, center, clothing sample.

        self.interrupted = False

    def update(self, centers, now, *, selected=None, clothing=None, person_count=None):
        if person_count is None:
            person_count = len(centers)
        if person_count > 1 or (self.single_reference and
                                now - self.single_reference[1] > SINGLE_RECOVERY_S):
            self.single_reference = None
        self.last_seen = {track: sample for track, sample in self.last_seen.items()
                          if 0 <= now - sample[1] <= TRACK_MEMORY_S}
        if not centers:
            self.interrupted = True
        if self.single_reference and len(centers) == 1:
            track, _, old, reference = self.single_reference
            center = centers[0]
            displacement = dist(center, old)
            competing = any(other != track and dist(center, point) <= MAX_DISTANCE
                            for other, (point, _) in self.last_seen.items())
            reconnect = self.interrupted or track not in self.last_seen or displacement > MAX_DISTANCE
            if (track == selected and reconnect and not competing
                    and displacement <= min(0.5, 2.0 * reference[0])):
                if clothing is None or not self._similar(reference, clothing):
                    # Keep the selection pending while the single person is unconfirmed.
                    self.interrupted = True
                    return [None]
                self.last_seen[track] = (center, now)
        by_track = {track: [] for track in self.last_seen}
        by_person = [[] for _ in centers]
        for track, (old, _) in self.last_seen.items():
            for i, center in enumerate(centers):
                distance = dist(old, center)
                if distance <= MAX_DISTANCE:
                    by_track[track].append((distance, i))
                    by_person[i].append((distance, track))

        preferred_person = {track: unique_nearest(nearby) for track, nearby in by_track.items()}
        ids = [None] * len(centers)
        for i, nearby in enumerate(by_person):
            track = unique_nearest(nearby)
            if track is not None and preferred_person[track] == i:
                ids[i] = track

        # With no unique association, discard the old identities involved in
        # the overlap. An empty frame, in contrast, only ages an absent track.
        unresolved = {track for track, nearby in by_track.items() if nearby and track not in ids}
        for track in unresolved:
            del self.last_seen[track]
        for i, center in enumerate(centers):
            if ids[i] is None:
                touching = any(j != i and dist(center, other) < MATCH_MARGIN
                               for j, other in enumerate(centers))
                if touching or any(track in unresolved for _, track in by_person[i]):
                    continue
                ids[i] = self.next_id
                self.next_id += 1
            self.last_seen[ids[i]] = (center, now)
        if any(track is not None for track in ids):
            self.interrupted = False
        if person_count == 1 and len(ids) == 1 and ids[0] is not None:
            if selected is not None and ids[0] != selected:
                self.single_reference = None
            elif clothing is not None:
                self.single_reference = (ids[0], now, centers[0], clothing)
        return ids

    @staticmethod
    def _similar(reference, current):
        old_width, old_colors = reference
        width, colors = current
        if not 0.60 <= width / old_width <= 1.65:
            return False
        # At least three of four upper-torso patches must agree in Lab space.
        return sum(dist(a, b) <= 32 for a, b in zip(old_colors, colors)) >= 3

    def remembers(self, track):
        return track in self.last_seen or (
            self.single_reference is not None and self.single_reference[0] == track)
