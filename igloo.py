import math
import bisect

import cadquery as cq

class Igloo:
    HEIGHT = 46

    DIAMETER = 86

    BLOCK_GAP = 0.1

    CUT_MARGIN = 1

    TURN_COUNT = 6

    KEY_LENGTH = 14

    RAMP_START = 0.3

    BLOCK_LENGTH = 18

    SECTION_STEP = math.radians(10)

    PROFILE_STEPS = 1000

    WALL_THICKNESS = 6

    MIN_BLOCK_COUNT = 4

    PROFILE_SAMPLES = 6

    def __init__(self):
        self.radius = self.DIAMETER/2

        self.lengths = self.arc_lengths()
        self.length = self.lengths[-1]

        self.course_length = (self.length - self.KEY_LENGTH)/(self.TURN_COUNT - 1 + self.RAMP_START)
        self.ramp_length = self.RAMP_START*self.course_length

        self.spiral_angle = 2*math.pi*self.TURN_COUNT
        self.key_start = self.spiral(self.spiral_angle - 2*math.pi)

    def ellipse(self, parameter):
        return (self.radius*math.cos(parameter), self.HEIGHT*math.sin(parameter))

    def arc_lengths(self):
        lengths = [0]

        for index in range(self.PROFILE_STEPS):
            start = self.ellipse(math.pi/2*index/self.PROFILE_STEPS)
            end = self.ellipse(math.pi/2*(index + 1)/self.PROFILE_STEPS)

            lengths.append(lengths[-1] + math.dist(start, end))

        return lengths

    def parameter(self, length):
        index = min(bisect.bisect(self.lengths, length), self.PROFILE_STEPS) - 1

        fraction = (length - self.lengths[index])/(self.lengths[index + 1] - self.lengths[index])

        return math.pi/2*(index + fraction)/self.PROFILE_STEPS

    def profile(self, length, offset):
        if length < 0:
            return (self.radius + offset, length)

        parameter = self.parameter(length)

        radius, height = self.ellipse(parameter)

        normal_radius = self.HEIGHT*math.cos(parameter)
        normal_height = self.radius*math.sin(parameter)

        norm = math.hypot(normal_radius, normal_height)

        return (radius + offset*normal_radius/norm, height + offset*normal_height/norm)

    def point(self, angle, length, offset):
        radius, height = self.profile(length, offset)

        return cq.Vector(radius*math.cos(angle), radius*math.sin(angle), height)

    def spiral(self, angle):
        return self.ramp_length + self.course_length*angle/(2*math.pi)

    def bed(self, angle):
        return -self.CUT_MARGIN if angle < 2*math.pi else self.spiral(angle - 2*math.pi) + self.BLOCK_GAP/2

    def section(self, angle, low, high, inner, outer):
        samples = [low + (high - low)*index/(self.PROFILE_SAMPLES - 1) for index in range(self.PROFILE_SAMPLES)]

        inner_points = [self.point(angle, length, inner) for length in samples]
        outer_points = [self.point(angle, length, outer) for length in reversed(samples)]

        return cq.Wire.assembleEdges([
            cq.Edge.makeSpline(inner_points),
            cq.Edge.makeLine(inner_points[-1], outer_points[0]),
            cq.Edge.makeSpline(outer_points),
            cq.Edge.makeLine(outer_points[-1], inner_points[0])
        ])

    def loft(self, start, end, low, high, inner, outer):
        count = max(2, math.ceil((end - start)/self.SECTION_STEP)) + 1

        angles = [start + (end - start)*index/(count - 1) for index in range(count)]

        return cq.Solid.makeLoft([self.section(angle, low(angle), high(angle), inner, outer) for angle in angles])

    def ground(self):
        return cq.Solid.makeBox(self.DIAMETER*2, self.DIAMETER*2, self.HEIGHT*2, cq.Vector(-self.DIAMETER, -self.DIAMETER, 0))

    def block_count(self, turn):
        middle = self.spiral(2*math.pi*turn) - self.course_length/2

        radius, _ = self.profile(middle, 0)

        return max(self.MIN_BLOCK_COUNT, round(2*math.pi*radius/self.BLOCK_LENGTH))

    def joints(self):
        joints = [0]

        for turn in range(self.TURN_COUNT):
            count = self.block_count(turn)
            step = 2*math.pi/count
            offset = 0 if turn < 2 else (turn % 2)*step/2

            joints += [2*math.pi*turn + offset + index*step for index in range(count)]

        return sorted(set(joints + [self.spiral_angle]))

    def block(self, start, end):
        top = self.spiral(end) - self.BLOCK_GAP/2

        radius, _ = self.profile(top, -self.WALL_THICKNESS/2)

        margin = self.BLOCK_GAP/2/radius

        solid = self.loft(
            start + margin,
            end - margin,
            self.bed,
            lambda angle: self.spiral(angle) - self.BLOCK_GAP/2,
            -self.WALL_THICKNESS/2,
            self.WALL_THICKNESS/2
        )

        return solid.intersect(self.ground()) if start < 2*math.pi else solid

    def blocks(self):
        joints = self.joints()

        return [self.block(start, end) for start, end in zip(joints, joints[1:])]

    def key(self):
        inner = -self.WALL_THICKNESS/2
        outer = self.WALL_THICKNESS/2

        samples = [self.key_start + (self.length - self.key_start)*index/(self.PROFILE_SAMPLES - 1) for index in range(self.PROFILE_SAMPLES)]

        outer_points = [self.profile(length, outer) for length in samples]
        inner_points = [self.profile(length, inner) for length in reversed(samples)]

        cap = (
            cq.Workplane('XZ')
            .moveTo(*outer_points[0])
            .spline(outer_points[1:], includeCurrent=True)
            .lineTo(*inner_points[0])
            .spline(inner_points[1:], includeCurrent=True)
            .close()
            .revolve(360, (0, 0, 0), (0, 1, 0))
            .val()
        )

        start = self.spiral_angle - 2*math.pi

        for half in range(2):
            cutter = self.loft(
                start + half*math.pi,
                start + (half + 1)*math.pi,
                lambda angle: self.key_start - self.CUT_MARGIN,
                lambda angle: self.spiral(angle) + self.BLOCK_GAP/2,
                inner - self.CUT_MARGIN,
                outer + self.CUT_MARGIN
            )

            cap = cap.cut(cutter)

        return cap

SNOW = 'hsl(200, 30%, 92%)'

igloo = Igloo()

show_object(igloo.blocks(), SNOW)
show_object(igloo.key(), SNOW)
