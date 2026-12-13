use super::*;
use crate::{ BgcError, Tolerance };

#[derive(Debug)]
pub struct Line {
    pub start_point: Point,
    pub end_point: Point,
}

impl Line {
    pub fn new(start_point: Point, end_point: Point) -> Self {
        Self {
            start_point,
            end_point
        }
    }

    pub fn length(&self) -> f64 {
        self.start_point.distance_to(&self.end_point)
    }

    pub fn direction(&self, tol: &Tolerance) -> Vector {
        (self.end_point - self.start_point).normal(tol)
    }

    /// Calculates the closest point on this line to input point.
    ///
    /// p0(x0, y0, z0) -> (x - x1)/l = (y - y1)/m = (z - z1)/n
    ///
    /// pa(xa, ya, za) <br>
    /// xa = x1 + lt <br>
    /// ya = y1 + mt <br>
    /// za = z1 + nt <br>
    /// t = (x0 - x1)l + (y0 - y1)m + (z0 - z1)n
    pub fn closest_point(&self, p0: &Point, extends: bool, tol: &Tolerance) -> Point {
        if p0.is_equal_to(&self.start_point, tol) {
            return self.start_point;
        }
        if p0.is_equal_to(&self.end_point, tol) {
            return self.end_point;
        }

        let uvec = self.direction(tol);

        let t = (p0.x - self.start_point.x) * uvec.x
              + (p0.y - self.start_point.y) * uvec.y
              + (p0.z - self.start_point.z) * uvec.z;

        let mut closest = Point::new(
            self.start_point.x + uvec.x * t,
            self.start_point.y + uvec.y * t,
            self.start_point.z + uvec.z * t
        );

        if !extends {
            let to_closest = (closest - self.start_point).normal(tol);

            if to_closest.is_equal_to(&(uvec * -1.0), tol) {
                closest = self.start_point;
            } else if self.length() < closest.distance_to(&self.start_point) {
                closest = self.end_point;
            }
        }

        closest
    }

    /// Returns the distance between this line and a point.
    pub fn distance_to(&self, point: &Point, extends: bool, tol: &Tolerance) -> f64 {
        let closest = self.closest_point(point, extends, tol);
        point.distance_to(&closest)
    }

    /// Returns the squared distance between this line and a point.
    /// Avoids square root calculation for faster tolerance checks.
    pub fn distance_squared_to(&self, point: &Point, extends: bool, tol: &Tolerance) -> f64 {
        let closest = self.closest_point(point, extends, tol);
        point.distance_squared_to(&closest)
    }

    /// Determines if input point lies on this line.
    pub fn contains(&self, p: &Point, extends: bool, tol: &Tolerance) -> bool {
        if p.is_equal_to(&self.start_point, tol) || p.is_equal_to(&self.end_point, tol) {
            return true;
        }

        let closest = self.closest_point(p, extends, tol);

        closest.is_equal_to(p, tol)
    }

    /// Determines if input line is parallel to this line.
    pub fn is_parallel(&self, l: &Self, tol: &Tolerance) -> bool {
        let closest_start = l.closest_point(&self.start_point, true, tol);
        let closest_end = l.closest_point(&self.end_point, true, tol);

        let dir_start = (closest_start - self.start_point).normal(tol);
        let dir_end = (closest_end - self.end_point).normal(tol);

        if !dir_start.is_equal_to(&dir_end, tol) {
            return false;
        }

        let dist_start = self.start_point.distance_to(&closest_start);
        let dist_end = self.end_point.distance_to(&closest_end);

        let dir_self = self.direction(tol);
        let dir_other = l.direction(tol);

        (dist_start - dist_end).abs() <= tol.equal_point()
            && (dir_self.is_equal_to(&dir_other, tol)
                || dir_self.is_equal_to(&(dir_other * -1.0), tol))
    }

    /// Determines if input plane is parallel to this line.
    pub fn is_parallel_with_plane(&self, plane: &Plane, tol: &Tolerance) -> bool {
        if self.start_point.is_equal_to(&self.end_point, tol) {
            return false;
        }

        let nvec = plane.get_normal_vector(tol);
        let in_prod = nvec.inner_product(&self.direction(tol));

        in_prod.abs() < tol.equal_vector
    }

    /// Calculates intersection points of input curve and this line.
    pub fn intersect_with<T>(
        &self,
        other: &T,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError>
    where
        T: Curve
    {
        other.intersect_with_line(self, extends, tol)
    }

    /// Calculates the point on this line a distance from the starting point.
    pub fn point_at_dist(
        &self,
        distance: f64,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Point, BgcError>
    {
        if distance.abs() < tol.equal_point() {
            return Ok(self.start_point);
        } else if (self.length() - distance).abs() < tol.equal_point() {
            return Ok(self.end_point);
        }

        if !extends && (distance < 0.0 || self.length() < distance) {
            return Err(BgcError::InvalidInput);
        }

        Ok(self.start_point + self.direction(tol) * distance)
    }

    /// Transforms this point to the coordinate system of the transformation matrix
    ///
    /// \[M\] * l = l'
    pub fn transform(&self, mat: &Matrix3d, tol: &Tolerance) -> Result<Self, BgcError> {
        let start_point = self.start_point.transform(mat, tol)?;
        let end_point = self.end_point.transform(mat, tol)?;

        Ok(Self::new(start_point, end_point))
    }
}

impl Curve for Line {
    /// Calculates an intersection point of two lines
    ///
    /// line1 = (x - x1)/l1 = (y - y1)/m1 = (z - z1)/n1 ... this line <br>
    /// line2 = (x - x2)/l2 = (y - y2)/m2 = (z - z2)/n2 ... other line
    ///
    /// ix1 = x1 + l1\*L1, iy1 = y1 + m1\*L1, iz1 = z1 + n1\*L1 ... intersection point on line1 <br>
    /// ix2 = x2 + l2\*L2, iy2 = y2 + m2\*L2, iz2 = z2 + n2\*L2 ... intersection point on line2
    ///
    /// L1 = (S2\*Q + S1)/(1 - Q^2) <br>
    /// L2 = (S1\*Q + S2)/(1 - Q^2) <br>
    /// Q = l1\*l2 + m1\*m2 + n1\*n2 <br>
    /// S1 = l1\*X + m1\*Y +n1\*Z <br>
    /// S2 = -(l2\*X + m2\*Y + n2\*Z) <br>
    /// X = x2 - x1, Y = y2 - y1, Z = z2 - z1
    fn intersect_with_line(
        &self,
        other: &Self,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        if self.length() < tol.equal_point() || other.length() < tol.equal_point() {
            return Err(BgcError::InvalidInput);
        }

        if self.is_parallel(other, tol) {
            if other.contains(&self.start_point, true, tol) {
                if extends {
                    return Err(BgcError::InvalidInput);
                }
                let dir = self.direction(tol);
                let len = self.length();
                let t1 = (other.start_point - self.start_point).inner_product(&dir);
                let t2 = (other.end_point - self.start_point).inner_product(&dir);
                let (min_t, max_t) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
                let overlap_start = min_t.max(0.0);
                let overlap_end = max_t.min(len);
                if overlap_end - overlap_start > tol.equal_point() {
                    return Err(BgcError::InvalidInput);
                }
                if overlap_end - overlap_start >= -tol.equal_point() {
                    return Ok(vec![self.start_point + dir * ((overlap_start + overlap_end) * 0.5)]);
                }
            }
            return Ok(Vec::new());
        }

        if self.start_point.is_equal_to(&other.start_point, tol)
            || self.start_point.is_equal_to(&other.end_point, tol)
        {
            return Ok(vec![self.start_point]);
        }
        if self.end_point.is_equal_to(&other.start_point, tol)
            || self.end_point.is_equal_to(&other.end_point, tol)
        {
            return Ok(vec![self.end_point]);
        }

        let dir1 = self.direction(tol);
        let dir2 = other.direction(tol);

        let q = dir1.inner_product(&dir2);

        let start_to_start = other.start_point - self.start_point;

        let s1 = dir1.inner_product(&start_to_start);
        let s2 = -(dir2.inner_product(&start_to_start));

        let l1 = (s2 * q + s1) / (1.0 - q * q);
        let l2 = (s1 * q + s2) / (1.0 - q * q);

        let int_p1 = self.start_point + dir1 * l1;
        let int_p2 = other.start_point + dir2 * l2;

        if !self.contains(&int_p1, extends, tol) || !other.contains(&int_p2, extends, tol) {
            return Ok(Vec::new());
        }

        if int_p1.is_equal_to(&int_p2, tol) {
            return Ok(vec![int_p1]);
        }

        Ok(Vec::new())
    }

    fn intersect_with_arc(
        &self,
        other: &Arc,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        other.intersect_with_line(self, extends, tol)
    }

    fn intersect_with_plane(
        &self,
        other: &Plane,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        if self.length() < tol.equal_point()
            || other.get_normal_vector(tol).length() < tol.equal_vector()
        {
            return Err(BgcError::InvalidInput);
        }

        let start_in = other.contains(&self.start_point, tol);
        let end_in = other.contains(&self.end_point, tol);

        if start_in && end_in {
            return Err(BgcError::InvalidInput);
        }
        if start_in {
            return Ok(vec![self.start_point]);
        }
        if end_in {
            return Ok(vec![self.end_point]);
        }

        let v = self.start_point - self.end_point;

        let denominator = other.param_a * v.x + other.param_b * v.y + other.param_c * v.z;
        if denominator.abs() < tol.calculation() {
            return Ok(Vec::new());
        }

        let numerator = other.param_a * self.start_point.x
            + other.param_b * self.start_point.y
            + other.param_c * self.start_point.z
            + other.param_d;
        let u = numerator / denominator;

        let ipoint = self.start_point + (self.end_point - self.start_point) * u;

        if !self.contains(&ipoint, extends, tol) {
            return Ok(Vec::new());
        }

        Ok(vec![ipoint])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_length() {
        let l = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(1.0, 1.0, 0.0));
        assert!((l.length() - 2.0_f64.sqrt()).abs() < Tolerance::default().equal_point());
    }

    #[test]
    fn line_closest_point() {
        let l = Line::new(
            Point::new(1379.591836, 1159.400383, 0.0),
            Point::new(3079.683229, 2067.058311, 0.0)
        );

        let p = l.closest_point(
            &Point::new(3908.885031, 1901.285447, 0.0),
            false,
            &Tolerance::default()
        );
        assert!(p.is_equal_to(
            &Point::new(3079.683229, 2067.058311, 0.0),
            &Tolerance::default()
        ));
        let p = l.closest_point(
            &Point::new(3908.885031, 1901.285447, 0.0),
            true,
            &Tolerance::default()
        );
        assert!(p.is_equal_to(
            &Point::new(3656.085482, 2374.792398, 0.0),
            &Tolerance::default()
        ));

        let p = l.closest_point(
            &Point::new(569.433291, 1366.238184, 0.0),
            false,
            &Tolerance::default()
        );
        assert!(p.is_equal_to(
            &Point::new(1379.591836, 1159.400383, 0.0),
            &Tolerance::default()
        ));
        let p = l.closest_point(
            &Point::new(569.433291, 1366.238184, 0.0),
            true,
            &Tolerance::default()
        );
        assert!(p.is_equal_to(
            &Point::new(835.069873, 868.686791, 0.0),
            &Tolerance::default()
        ));
    }

    #[test]
    fn line_is_on() {
        let l = Line::new(Point::new(-26.0564, -13.8449, 0.0), Point::new(44.2176, 19.9981, 0.0));

        assert!(l.contains(&Point::new(0.2074, -1.1966, 0.0), true, &Tolerance::default()));
        assert!(l.contains(&Point::new(-26.0564, -13.8449, 0.0), true, &Tolerance::default()));
        assert!(l.contains(&Point::new(44.2176, 19.9981, 0.0), true, &Tolerance::default()));

        assert!(!l.contains(&Point::new(-35.0660, -18.1838, 0.0), false, &Tolerance::default()));
        assert!(l.contains(&Point::new(-35.0660, -18.1838, 0.0), true, &Tolerance::default()));
        assert!(!l.contains(&Point::new(57.7321, 26.5065, 0.0), false, &Tolerance::default()));
        assert!(l.contains(&Point::new(57.7321, 26.5065, 0.0), true, &Tolerance::default()));

        assert!(!l.contains(&Point::new(-12.6810, -2.9175, 0.0), true, &Tolerance::default()));
        assert!(!l.contains(&Point::new(18.7406, 5.9941, 0.0), true, &Tolerance::default()));
    }

    #[test]
    fn line_intersect_with_line_xy_axis_first_quadrant() {
        let l1 = Line::new(Point::new(1.0, 1.0, 0.0), Point::new(7.0, 7.0, 0.0));
        let l2 = Line::new(Point::new(2.0, 6.0, 0.0), Point::new(6.0, 1.0, 0.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(34.0/9.0, 34.0/9.0, 0.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_xy_axis_first_quadrant_fail() {
        let l1 = Line::new(Point::new(1.0, 1.0, 0.0), Point::new(7.0, 7.0, 0.0));
        let l2 = Line::new(Point::new(6.0, 1.0, 0.0), Point::new(6.0, 1.0, 0.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(_ip) => {
                panic!("this test should be error.");
            },
            Err(error) => {
                assert_eq!(error, BgcError::InvalidInput);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_xy_axis_second_quadrant() {
        let l1 = Line::new(Point::new(-4.0, 4.0, 0.0), Point::new(-1.0, 1.0, 0.0));
        let l2 = Line::new(Point::new(-3.0, 1.0, 0.0), Point::new(-1.0, 3.0, 0.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(-2.0, 2.0, 0.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_xy_axis_third_quadrant() {
        let l1 = Line::new(Point::new(-4.0, -4.0, 0.0), Point::new(-1.0, -1.0, 0.0));
        let l2 = Line::new(Point::new(-3.0, -1.0, 0.0), Point::new(-1.0, -3.0, 0.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(-2.0, -2.0, 0.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_xy_axis_fourth_quadrant() {
        let l1 = Line::new(Point::new(4.0, -4.0, 0.0), Point::new(1.0, -1.0, 0.0));
        let l2 = Line::new(Point::new(3.0, -1.0, 0.0), Point::new(1.0, -3.0, 0.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(2.0, -2.0, 0.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_yz_axis() {
        let l1 = Line::new(Point::new(0.0, 4.0, -4.0), Point::new(0.0, 1.0, -1.0));
        let l2 = Line::new(Point::new(0.0, 3.0, -1.0), Point::new(0.0, 1.0, -3.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(0.0, 2.0, -2.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_xz_axis() {
        let l1 = Line::new(Point::new(4.0, 0.0, -4.0), Point::new(1.0, 0.0, -1.0));
        let l2 = Line::new(Point::new(3.0, 0.0, -1.0), Point::new(1.0, 0.0, -3.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(2.0, 0.0, -2.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_entpoints() {
        let l1 = Line::new(Point::new(0.0, 6.0, 5.0), Point::new(8.0, 0.0, 3.0));
        let l2 = Line::new(Point::new(1.0, 0.0, 10.0), Point::new(8.0, 0.0, 3.0));

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(8.0, 0.0, 3.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };
    }

    #[test]
    fn line_intersect_with_line_with_extend() {
        let l1 = Line::new(
            Point::new(268.3669, 445.9483, 0.0),
            Point::new(1596.5413, 1349.3888, 0.0)
        );
        let l2 = Line::new(
            Point::new(1918.3457, 1355.2363, 0.0),
            Point::new(2588.2839, 355.3119, 0.0)
        );

        let p = l1.intersect_with(&l2, false, &Tolerance::default());

        assert!(p.unwrap().is_empty());

        let p = l1.intersect_with(&l2, true, &Tolerance::default());

        match p {
            Ok(ip) => {
                assert!(ip[0].is_equal_to(
                    &Point::new(1820.2924, 1501.5870, 0.0),
                    &Tolerance::default()
                ));
            },
            Err(error) => {
                panic!("error in intersect_with_line: {:?}", error);
            },
        };

        let l3 = Line::new(
            Point::new(268.3669, 445.9483, 10.0),
            Point::new(1596.5413, 1349.3888, 10.0)
        );

        let p = l1.intersect_with(&l3, true, &Tolerance::default());

        assert!(p.unwrap().is_empty());

        let l4 = Line::new(
            Point::new(1918.3457, 1355.2363, 10.0),
            Point::new(2588.2839, 355.3119, 10.0)
        );

        let p = l1.intersect_with(&l4, true, &Tolerance::default());

        assert!(p.unwrap().is_empty());
    }

    #[test]
    fn line_get_point_at_dist() {
        let l = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(3.0, 3.0, 0.0));

        if let Ok(p) = l.point_at_dist(2_f64.sqrt(), false, &Tolerance::default()) {
            assert!(p.is_equal_to(&Point::new(1.0, 1.0, 0.0), &Tolerance::default()));
        } else {
            panic!("this test should not be error.");
        }

        if let Err(error) = l.point_at_dist(5.0, false, &Tolerance::default()) {
            assert_eq!(error, BgcError::InvalidInput);
        } else {
            panic!("this test should be error.");
        }

        if let Ok(p) = l.point_at_dist(18_f64.sqrt(), false, &Tolerance::default()) {
            assert!(p.is_equal_to(&l.end_point, &Tolerance::default()));
        } else {
            panic!("this test should not be error.");
        }
    }

    #[test]
    fn line_intersect_with_xy_plane() {
        let plane = Plane { param_a: 1.0, param_b: 0.0, param_c: 0.0, param_d: -4.0 };
        let line = Line::new(Point::new(2.0, 2.0, 0.0), Point::new(6.0, 2.0, 0.0));

        if let Ok(ip) = line.intersect_with_plane(&plane, false, &Tolerance::default()) {
            assert!(ip[0].is_equal_to(
                &Point::new(4.0, 2.0, 0.0),
                &Tolerance::default()
            ), "intersection point is {:?}", ip);
        } else {
            panic!("this test should not be error.");
        }
    }

    #[test]
    fn test_parallel_xy_plane() {
        let line = Line::new(Point::new(1.0, 1.0, 2.0), Point::new(3.0, 3.0, 2.0));
        let plane = Plane { param_a: 0.0, param_b: 0.0, param_c: 1.0, param_d: -5.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), true);
    }

    #[test]
    fn test_not_parallel_xy_plane_intersecting() {
        let line = Line::new(Point::new(1.0, 1.0, 2.0), Point::new(3.0, 3.0, 5.0));
        let plane = Plane { param_a: 0.0, param_b: 0.0, param_c: 1.0, param_d: -5.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), false);
    }

    #[test]
    fn test_parallel_angled_plane() {
        let line = Line::new(Point::new(0.0, 1.0, 1.0), Point::new(2.0, 3.0, 3.0));
        let plane = Plane { param_a: 1.0, param_b: -1.0, param_c: 0.0, param_d: 2.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), true);
    }

    #[test]
    fn test_parallel_angled_plane_on_plane() {
        let line = Line::new(Point::new(0.0, 2.0, 1.0), Point::new(1.0, 3.0, 1.0));
        let plane = Plane { param_a: 0.0, param_b: 0.0, param_c: 1.0, param_d: -1.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), true);
    }

    #[test]
    fn test_parallel_general_case() {
        let line = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(1.0, 1.0, 1.0));
        let plane = Plane { param_a: 2.0, param_b: -2.0, param_c: 0.0, param_d: 0.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), true);
    }

    #[test]
    fn test_parallel_general_case_on_plane() {
        let line = Line::new(Point::new(1.0, 1.0, 1.0), Point::new(2.0, 2.0, 2.0));
        let plane = Plane { param_a: 1.0, param_b: -1.0, param_c: 0.0, param_d: 0.0 };

        assert_eq!(line.is_parallel_with_plane(&plane, &Tolerance::default()), true);
    }

    #[test]
    fn line_intersect_with_arc_two_points() {
        let line = Line::new(Point::new(-10.0, 3.0, 0.0), Point::new(10.0, 3.0, 0.0));
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI, // Semicircle
        };
        let tol = Tolerance::default();

        let result = line.intersect_with_arc(&arc, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 2);
                // Intersections should be at (4, 3) and (-4, 3)
                let p1 = Point::new(4.0, 3.0, 0.0);
                let p2 = Point::new(-4.0, 3.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!("Expected two intersection points, but got error: {:?}", e),
        }
    }

    #[test]
    fn line_intersect_with_arc_no_intersection() {
        let line = Line::new(Point::new(-10.0, 6.0, 0.0), Point::new(10.0, 6.0, 0.0));
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let tol = Tolerance::default();

        let result = line.intersect_with_arc(&arc, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn line_intersect_with_arc_tangent() {
        let line = Line::new(Point::new(-10.0, 5.0, 0.0), Point::new(10.0, 5.0, 0.0));
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let tol = Tolerance::default();

        let result = line.intersect_with_arc(&arc, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(0.0, 5.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected a tangent point, but got error: {:?}", e),
        }
    }

    #[test]
    fn line_intersect_with_arc_endpoint() {
        let line = Line::new(Point::new(5.0, -5.0, 0.0), Point::new(5.0, 5.0, 0.0));
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let tol = Tolerance::default();

        let result = line.intersect_with_arc(&arc, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected an intersection at the endpoint, but got error: {:?}", e),
        }
    }

    #[test]
    fn line_intersect_with_arc_extends() {
        let line = Line::new(Point::new(6.0, 3.0, 0.0), Point::new(10.0, 3.0, 0.0));
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let tol = Tolerance::default();

        // Test with extends: false - should be no intersection
        let result_no_extends = line.intersect_with_arc(&arc, false, &tol).unwrap();
        assert!(result_no_extends.is_empty());

        // Test with extends: true - should be two intersections
        let result_extends = line.intersect_with_arc(&arc, true, &tol);
        match result_extends {
            Ok(points) => {
                 assert_eq!(points.len(), 2);
                let p1 = Point::new(4.0, 3.0, 0.0);
                let p2 = Point::new(-4.0, 3.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!("Expected two intersection points with extend=true, but got error: {:?}", e),
        }
    }

    #[test]
    fn line_intersect_with_line_parallel() {
        let l1 = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(1.0, 0.0, 0.0));
        let l2 = Line::new(Point::new(0.0, 1.0, 0.0), Point::new(1.0, 1.0, 0.0));
        let tol = Tolerance::default();

        let result = l1.intersect_with_line(&l2, true, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn line_intersect_with_line_coincident() {
        let l1 = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(2.0, 0.0, 0.0));
        let l2 = Line::new(Point::new(1.0, 0.0, 0.0), Point::new(3.0, 0.0, 0.0));
        let tol = Tolerance::default();

        let result = l1.intersect_with_line(&l2, true, &tol);
        assert!(result.is_err());
        assert_eq!(result.unwrap_err(), BgcError::InvalidInput);

        // Disjoint collinear segments: no intersection when extends = false, error when extends = true
        let l3 = Line::new(Point::new(3.0, 0.0, 0.0), Point::new(4.0, 0.0, 0.0));
        assert!(l1.intersect_with_line(&l3, false, &tol).unwrap().is_empty());
        assert_eq!(l1.intersect_with_line(&l3, true, &tol).unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn line_intersect_with_line_skew() {
        // Skew lines: not parallel and do not intersect
        let l1 = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(1.0, 0.0, 0.0)); // Along X-axis
        let l2 = Line::new(Point::new(0.0, 1.0, 1.0), Point::new(0.0, 2.0, 1.0)); // Along Y-axis, but at z=1
        let tol = Tolerance::default();

        let result = l1.intersect_with_line(&l2, true, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn line_near_parallel_intersection() {
        let tol = Tolerance::default();

        // Line 1: along X-axis
        let l1 = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(100.0, 0.0, 0.0));

        // Line 2: slightly angled (0.0001 radians)
        let angle: f64 = 0.0001;
        let l2 = Line::new(
            Point::new(0.0, 1.0, 0.0),
            Point::new(100.0, 1.0 + 100.0 * angle.tan(), 0.0)
        );

        // They should intersect at a very distant point: y = 0 => 1 + x*tan(angle) = 0 => x = -1/tan(angle)
        let result = l1.intersect_with(&l2, true, &tol);
        match result {
            Ok(points) => {
                let expected_x = -1.0 / angle.tan();
                assert!((points[0].x - expected_x).abs() < 1.0); // Allow some drift for very distant points
                assert!(points[0].y.abs() < tol.calculation());
            },
            Err(e) => panic!("Near-parallel lines should intersect when extended: {:?}", e),
        }
    }

    #[test]
    fn line_extreme_scale_robustness() {
        let tol = Tolerance::default();

        // 1. Large scale line (100,000km range - Earth scale)
        let l_large = Line::new(
            Point::new(0.0, 0.0, 0.0),
            Point::new(1.0e8, 1.0e8, 1.0e8)
        );
        let p_large = Point::new(1.0e8 + 1.0, 1.0e8 + 1.0, 1.0e8 + 1.0);
        let closest = l_large.closest_point(&p_large, true, &tol);

        // At 10^8 scale, 1.0e-4 tolerance is still challenging for some operations,
        // but closest_point should handle this well.
        assert!(closest.is_equal_to(&p_large, &tol));

        // 2. Extremely short line (near-zero length)
        let l_short = Line::new(
            Point::new(1.0, 1.0, 1.0),
            Point::new(1.0 + 1.0e-12, 1.0, 1.0)
        );

        // Direction should handle near-zero length (returns original vector in current implementation)
        let dir = l_short.direction(&tol);
        assert!(dir.is_equal_to(&Vector::new(1.0e-12, 0.0, 0.0), &tol));

        // Closest point should still work (should snap to start/end or handle it)
        let p_off = Point::new(1.5, 2.0, 1.0);
        let closest_short = l_short.closest_point(&p_off, false, &tol);
        // Should snap to end_point since it's the closest within the segment
        assert!(closest_short.is_equal_to(&l_short.end_point, &tol));
    }

    #[test]
    fn line_intersect_with_plane_coincident() {
        let tol = Tolerance::default();
        // Line lies entirely on x - y = 0 plane
        let line = Line::new(Point::new(1.0, 1.0, 1.0), Point::new(2.0, 2.0, 2.0));
        let plane = Plane { param_a: 1.0, param_b: -1.0, param_c: 0.0, param_d: 0.0 };

        let result = line.intersect_with_plane(&plane, false, &tol);
        assert!(result.is_err());
        assert_eq!(result.unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn line_intersect_with_plane_parallel() {
        let tol = Tolerance::default();
        // Line is parallel to x - y = 0 plane but offset by x += 1
        let line = Line::new(Point::new(2.0, 1.0, 1.0), Point::new(3.0, 2.0, 2.0));
        let plane = Plane { param_a: 1.0, param_b: -1.0, param_c: 0.0, param_d: 0.0 };

        let result = line.intersect_with_plane(&plane, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn line_intersect_with_plane_extends() {
        let tol = Tolerance::default();
        let line = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(2.0, 0.0, 0.0));
        let plane = Plane { param_a: 1.0, param_b: 0.0, param_c: 0.0, param_d: -5.0 };

        assert!(line.intersect_with_plane(&plane, false, &tol).unwrap().is_empty());
        let res_ext = line.intersect_with_plane(&plane, true, &tol).unwrap();
        assert_eq!(res_ext.len(), 1);
        assert!(res_ext[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
    }

    #[test]
    fn line_intersect_with_plane_touch_endpoint() {
        let tol = Tolerance::default();
        // Line starts on x - y = 0 plane at (1, 1, 1), but end is at (3, 2, 2) which is not on plane
        let line = Line::new(Point::new(1.0, 1.0, 1.0), Point::new(3.0, 2.0, 2.0));
        let plane = Plane { param_a: 1.0, param_b: -1.0, param_c: 0.0, param_d: 0.0 };

        let result = line.intersect_with_plane(&plane, false, &tol).unwrap();
        assert_eq!(result.len(), 1);
        assert!(result[0].is_equal_to(&Point::new(1.0, 1.0, 1.0), &tol));
    }

    #[test]
    fn line_intersect_with_plane_extreme_scale() {
        let tol = Tolerance::default();
        // Large scale line (10^8 units) intersecting x = 10.0 plane
        let line = Line::new(Point::new(0.0, 0.0, 0.0), Point::new(1.0e8, 0.0, 0.0));
        let plane = Plane { param_a: 1.0, param_b: 0.0, param_c: 0.0, param_d: -10.0 };

        let result = line.intersect_with_plane(&plane, false, &tol).unwrap();
        assert_eq!(result.len(), 1);
        assert!(result[0].is_equal_to(&Point::new(10.0, 0.0, 0.0), &tol));
    }
}
