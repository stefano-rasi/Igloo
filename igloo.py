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

    FRAME_WIDTH = 4

    DOOR_ANGLE = math.pi
    DOOR_WIDTH = 16
    DOOR_HEIGHT = 20

    BLOCK_LENGTH = 18

    WALL_SAMPLES = 40

    SECTION_STEP = math.radians(10)

    PROFILE_STEPS = 1000

    WALL_THICKNESS = 6

    VOUSSOIR_COUNT = 3

    MIN_BLOCK_COUNT = 4

    PROFILE_SAMPLES = 6

    CENTERING_WALL = 3
    CENTERING_CLEARANCE = 0.3

    TUNNEL_LENGTH = 21
    TUNNEL_COURSE_COUNT = 1
    TUNNEL_BLOCK_LENGTH = 14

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

    def samples(self, low, high, count):
        return [low + (high - low)*index/(count - 1) for index in range(count)]

    def section(self, angle, low, high, inner, outer):
        samples = self.samples(low, high, self.PROFILE_SAMPLES)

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

    def revolve(self, start, inner, outer, count):
        samples = self.samples(start, self.length, count)

        outer_points = [self.profile(length, outer) for length in samples]

        profile = cq.Workplane('XZ').moveTo(*outer_points[0]).spline(outer_points[1:], includeCurrent=True)

        if inner is None:
            profile = profile.lineTo(0, self.profile(start, outer)[1])
        else:
            inner_points = [self.profile(length, inner) for length in reversed(samples)]

            profile = profile.lineTo(*inner_points[0]).spline(inner_points[1:], includeCurrent=True)

        return profile.close().revolve(360, (0, 0, 0), (0, 1, 0)).val()

    def door_plane(self, start):
        side = cq.Vector(-math.sin(self.DOOR_ANGLE), math.cos(self.DOOR_ANGLE), 0)

        direction = cq.Vector(math.cos(self.DOOR_ANGLE), math.sin(self.DOOR_ANGLE), 0)

        return cq.Workplane(cq.Plane(origin=direction*start, xDir=side, normal=direction))

    def door_prism(self, offset, bottom, start, end):
        spring = self.DOOR_HEIGHT - self.DOOR_WIDTH/2

        half_width = self.DOOR_WIDTH/2 + offset

        return (
            self.door_plane(start)
            .moveTo(-half_width, bottom)
            .lineTo(-half_width, spring)
            .threePointArc((0, spring + half_width), (half_width, spring))
            .lineTo(half_width, bottom)
            .close()
            .extrude(end - start)
            .val()
        )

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

        door = self.door_prism(self.FRAME_WIDTH + self.BLOCK_GAP/2, -self.CUT_MARGIN, 0, self.DIAMETER)

        return [
            solid
            for start, end in zip(joints, joints[1:])
            for solid in self.block(start, end).cut(door).Solids()
        ]

    def key(self):
        inner = -self.WALL_THICKNESS/2
        outer = self.WALL_THICKNESS/2

        cap = self.revolve(self.key_start, inner, outer, self.PROFILE_SAMPLES)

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

    def opening(self, start, end):
        return self.door_prism(0, -self.CUT_MARGIN, start, end)

    def frame(self):
        wall = self.revolve(-self.CUT_MARGIN, -self.WALL_THICKNESS/2, self.WALL_THICKNESS/2, self.WALL_SAMPLES)

        return (
            self.door_prism(self.FRAME_WIDTH, 0, 0, self.DIAMETER)
            .intersect(wall.intersect(self.ground()))
            .cut(self.opening(0, self.DIAMETER))
        )

    def tunnel_joints(self, offset):
        outside = self.radius + self.WALL_THICKNESS/2

        joints = [offset + index*self.TUNNEL_BLOCK_LENGTH for index in range(math.ceil(self.TUNNEL_LENGTH/self.TUNNEL_BLOCK_LENGTH) + 1)]

        return [0] + [outside + joint for joint in joints if 0 < joint < self.TUNNEL_LENGTH] + [outside + self.TUNNEL_LENGTH]

    def tunnel_pieces(self, outline, offset):
        joints = self.tunnel_joints(offset)

        pieces = []

        for index, (start, end) in enumerate(zip(joints, joints[1:])):
            start += 0 if index == 0 else self.BLOCK_GAP/2
            end -= 0 if index == len(joints) - 2 else self.BLOCK_GAP/2

            piece = outline(self.door_plane(start)).close().extrude(end - start).val()

            pieces.append(piece.cut(self.dome()) if index == 0 else piece)

        return pieces

    def dome(self):
        return self.revolve(-self.CUT_MARGIN, None, self.WALL_THICKNESS/2 + self.BLOCK_GAP, self.WALL_SAMPLES)

    def course_offset(self, course):
        return (course % 2)*self.TUNNEL_BLOCK_LENGTH/2

    def tunnel_walls(self):
        inner = self.DOOR_WIDTH/2
        outer = inner + self.FRAME_WIDTH

        height = (self.DOOR_HEIGHT - self.DOOR_WIDTH/2)/self.TUNNEL_COURSE_COUNT

        pieces = []

        for course in range(self.TUNNEL_COURSE_COUNT):
            bottom = course*height + (0 if course == 0 else self.BLOCK_GAP/2)
            top = (course + 1)*height - self.BLOCK_GAP/2

            for side in (-1, 1):
                points = [(side*inner, bottom), (side*outer, bottom), (side*outer, top), (side*inner, top)]

                pieces += self.tunnel_pieces(lambda workplane: workplane.polyline(points), self.course_offset(course))

        return pieces

    def voussoir(self, workplane, start, end):
        spring = self.DOOR_HEIGHT - self.DOOR_WIDTH/2

        inner = self.DOOR_WIDTH/2
        outer = inner + self.FRAME_WIDTH

        def point(radius, angle, offset):
            angle += math.asin(offset/radius)

            return (radius*math.cos(angle), spring + radius*math.sin(angle))

        middle = (start + end)/2
        gap = self.BLOCK_GAP/2

        return (
            workplane
            .moveTo(*point(inner, start, gap))
            .lineTo(*point(outer, start, gap))
            .threePointArc(point(outer, middle, 0), point(outer, end, -gap))
            .lineTo(*point(inner, end, -gap))
            .threePointArc(point(inner, middle, 0), point(inner, start, gap))
        )

    def vault(self):
        step = math.pi/self.VOUSSOIR_COUNT

        pieces = []

        for index in range(self.VOUSSOIR_COUNT):
            course = self.TUNNEL_COURSE_COUNT + min(index, self.VOUSSOIR_COUNT - 1 - index)

            pieces += self.tunnel_pieces(
                lambda workplane: self.voussoir(workplane, index*step, (index + 1)*step),
                self.course_offset(course)
            )

        return pieces

    def centering(self):
        end = self.radius + self.WALL_THICKNESS/2 + self.TUNNEL_LENGTH

        return (
            self.door_prism(-self.CENTERING_CLEARANCE, 0, 0, end)
            .cut(self.door_prism(-self.CENTERING_CLEARANCE - self.CENTERING_WALL, -self.CUT_MARGIN, 0, end + self.CUT_MARGIN))
            .cut(self.dome())
        )

WOOD = 'hsl(30, 25%, 40%)'
SNOW = 'hsl(200, 30%, 92%)'

def flip(solids):
    return [solid.rotate((0, 0, 0), (0, 0, 1), 180) for solid in solids]

igloo = Igloo()

show_object(flip(igloo.blocks()), SNOW)
show_object(flip([igloo.key()]), SNOW)
show_object(flip([igloo.frame()]), SNOW)
show_object(flip(igloo.tunnel_walls()), SNOW)
show_object(flip(igloo.vault()), SNOW)
show_object(flip([igloo.centering()]), WOOD, 0.5)
