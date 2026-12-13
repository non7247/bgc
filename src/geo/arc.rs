use super::*;
use crate::{ math::{self}, BgcError, Tolerance };

#[derive(Debug)]
pub struct Arc {
    pub center_point: Point,
    pub x_axis: Vector,
    pub y_axis: Vector,
    pub radius: f64,
    pub start_angle: f64,
    pub end_angle: f64,
}

impl Arc {
    /// Creates a new `Arc` given center point, radius, start angle, end angle,
    /// and plane normal vector.
    pub fn new(
        center_point: Point,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        normal: Vector,
        tol: &Tolerance,
    ) -> Result<Self, BgcError> {
        if radius <= 0.0 {
            return Err(BgcError::InvalidInput);
        }

        let n = normal.normal(tol);
        if n.length() < tol.equal_vector() {
            return Err(BgcError::InvalidInput);
        }

        let (x_axis, y_axis) = if n.is_parallel_to(&Vector::z_axis(), tol) {
            let sign = if n.z >= 0.0 { 1.0 } else { -1.0 };
            (Vector::x_axis() * sign, Vector::y_axis())
        } else {
            let y_axis = n.outer_product(&Vector::z_axis()).normal(tol);
            let x_axis = y_axis.outer_product(&n).normal(tol);
            (x_axis, y_axis)
        };

        Ok(Self {
            center_point,
            x_axis,
            y_axis,
            radius,
            start_angle,
            end_angle,
        })
    }

    /// Creates an `Arc` from center point, start point, end point, and normal vector.
    pub fn from_center_start_end(
        center: &Point,
        start: &Point,
        end: &Point,
        normal: &Vector,
        tol: &Tolerance,
    ) -> Result<Self, BgcError> {
        let r_start = center.distance_to(start);
        let r_end = center.distance_to(end);

        if r_start < tol.equal_point() || (r_start - r_end).abs() > tol.equal_point() {
            return Err(BgcError::InvalidInput);
        }

        let n = normal.normal(tol);
        if n.length() < tol.equal_vector() {
            return Err(BgcError::InvalidInput);
        }

        let x_axis = (start - center).normal(tol);
        let y_axis = n.outer_product(&x_axis).normal(tol);

        let to_local = Matrix3d::transform_to_local(center, &x_axis, &y_axis, tol);
        let local_end = (end - center).transform(&to_local);
        let end_angle = local_end.angle_xy(tol);

        Ok(Self {
            center_point: *center,
            x_axis,
            y_axis,
            radius: r_start,
            start_angle: 0.0,
            end_angle,
        })
    }

    /// Makes an arc from three points.
    pub fn from_three_points(
        start_point: &Point,
        end_point: &Point,
        on_arc: &Point,
        tol: &Tolerance
    ) -> Result<Self, BgcError> {
        let to_start = (start_point - on_arc).normal(tol);
        let to_end = (end_point - on_arc).normal(tol);

        if to_start.is_equal_to(&(to_end * -1.0), tol) {
            return Err(BgcError::InvalidInput);
        }

        let nrm_vec = to_start.outer_product(&to_end);

        let mid1 = start_point.calc_middle_point(on_arc);
        let mid2 = end_point.calc_middle_point(on_arc);

        let line1 = Line::new(mid1, mid1 + to_start.outer_product(&nrm_vec));
        let line2 = Line::new(mid2, mid2 + to_end.outer_product(&nrm_vec));

        let Ok(ip) = line1.intersect_with_line(&line2, true, tol) else {
            return Err(BgcError::InvalidInput);
        };
        let Some(&center) = ip.first() else {
            return Err(BgcError::InvalidInput);
        };

        let radius = center.distance_to(on_arc);
        let x_axis = (start_point - center).normal(tol);

        let to_on_arc = (on_arc - center).normal(tol);
        let ref_vec = x_axis.outer_product(&to_on_arc);
        let y_axis = ref_vec.outer_product(&x_axis).normal(tol);

        let to_local = Matrix3d::transform_to_local(
            &center,
            &x_axis,
            &y_axis,
            tol
        );
        let local_end = (end_point - center).transform(&to_local);
        let end_angle = local_end.angle_xy(tol);

        Ok(Self { center_point: center,
                  x_axis,
                  y_axis,
                  radius,
                  start_angle: 0.0,
                  end_angle })
    }

    pub fn length(&self) -> f64 {
        self.calc_length_at_param(self.end_angle)
    }

    pub fn start_point(&self) -> Point {
        self.calc_point_at_param(self.start_angle)
    }

    pub fn end_point(&self) -> Point {
        self.calc_point_at_param(self.end_angle)
    }

    /// Calculates the closest point on this arc to input point.
    pub fn closest_point(
        &self,
        point: &Point,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Point, BgcError> {
        let mut local_point = point.transform(
            &Matrix3d::transform_to_local(
                &self.center_point,
                &self.x_axis,
                &self.y_axis,
                tol
            ),
            tol
        )?;
        local_point.z = 0.0;

        let line = Line::new(Point::origin(), local_point);
        let on_arc = line.point_at_dist(self.radius, true, tol)?;
        let angle = Arc::calc_angle_at_local_point(&on_arc, tol);

        if !extends && !self.is_param_in_range(angle, tol) {
            let to_start = self.start_point().distance_to(point);
            let to_end = self.end_point().distance_to(point);

            if to_start - to_end <= tol.equal_point() {
                Ok(self.start_point())
            } else {
                Ok(self.end_point())
            }
        } else {
            Ok(on_arc.transform(
                &Matrix3d::transform_to_world(
                    &self.center_point,
                    &self.x_axis,
                    &self.y_axis,
                    tol
                ),
                tol
            )?)
        }
    }

    /// Determines if input point lies on this arc.
    pub fn contains(&self, point: &Point, extends: bool, tol: &Tolerance) -> bool {
        if self.start_point().is_equal_to(point, tol) || self.end_point().is_equal_to(point, tol) {
            return true;
        }

        if let Ok(closest) = self.closest_point(point, extends, tol) {
            closest.is_equal_to(point, tol)
        } else {
            false
        }
    }

    pub fn containing_plane(&self, tol: &Tolerance) -> Plane {
        let z_axis = self.x_axis.outer_product(&self.y_axis);
        Plane::from_point_and_normal(&self.center_point, &z_axis, tol)
    }

    fn calc_angle_at_local_point(p: &Point, tol: &Tolerance) -> f64 {
        Vector::from(p).angle_xy(tol)
    }

    fn calc_point_at_param(&self, param: f64) -> Point {
        self.center_point + (self.x_axis * param.cos() + self.y_axis * param.sin()) * self.radius
    }

    fn calc_length_at_param(&self, param: f64) -> f64 {
        (param - self.start_angle) * self.radius
    }

    fn is_param_in_range(&self, param: f64, tol: &Tolerance) -> bool {
        if (self.start_angle - param).abs() < tol.calculation() ||
                (self.end_angle - param).abs() < tol.calculation() {
            return true;
        }

        if param < self.start_angle || self.end_angle < param {
            return false;
        }

        true
    }

    fn intersect_with_line_in_local(
        &self,
        other: &Line,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        let start = other.start_point;
        let dir = other.direction(tol).normal(tol);

        let a = dir.x * dir.x + dir.y * dir.y;
        let b = 2.0 * (start.x * dir.x + start.y * dir.y);
        let c = start.x * start.x + start.y * start.y - self.radius * self.radius;

        let roots = match math::quadratic_equation(a, b, c, tol) {
            Ok(r) => r,
            Err(BgcError::MustBeNoNegative) => return Ok(Vec::new()),
            Err(e) => return Err(e),
        };

        let p1 = other.point_at_dist(roots.0, true, tol)?;
        let p2 = other.point_at_dist(roots.1, true, tol)?;

        let mut points = Vec::new();
        if self.is_param_in_range(Arc::calc_angle_at_local_point(&p1, tol), tol) &&
                (extends || other.contains(&p1, false, tol)) {
            points.push(p1);
        }

        if !p1.is_equal_to(&p2, tol) &&
                self.is_param_in_range(Arc::calc_angle_at_local_point(&p2, tol), tol) &&
                (extends || other.contains(&p2, false, tol)) {
            points.push(p2);
        }

        Ok(points)
    }

    fn intersect_with_circle_in_local(
        &self,
        other_center: &Point,
        other_radius: f64,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        let r1 = self.radius;
        let r2 = other_radius;

        if Point::origin().is_equal_to(other_center, tol) {
            if (r1 - r2).abs() <= tol.equal_point() {
                return Err(BgcError::InvalidInput);
            }
            return Ok(Vec::new());
        }

        let other_dir = Vector::from(other_center).normal(tol);

        let dist = Point::origin().distance_to(other_center);
        if (dist - r1 - r2).abs() < tol.equal_point()
                || (r1 - (dist + r2)).abs() < tol.equal_point() {
            // two circles are tangent
            return Ok(vec![Point::origin() + other_dir * r1]);
        } else if (r2 - (dist + r1)).abs() < tol.equal_point() {
            // two circles are tangent
            return Ok(vec![Point::origin() - other_dir * r1]);
        } else if dist - r1 - r2 > 0.0 {
            // two circles are completely separate
            return Ok(Vec::new());
        }

        // check one circle is entirely contained within the other
        if (r1 - r2).abs() > tol.equal_point()
                && ((r1 > r2 && r1 > r2 + dist) || (r2 > r1 && r2 > r1 + dist)) {
            return Ok(Vec::new());
        }

        let a = other_center.x;
        let b = other_center.y;
        let d = dist;

        // Based on https://math.stackexchange.com/a/1367732
        // We place the first circle at the origin and the second at (d, 0).
        // x is the coordinate along the line connecting the centers.
        let x = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);

        let y_sq = r1 * r1 - x * x;
        if y_sq < 0.0 {
            // This can happen with floating point inaccuracies even after the initial checks,
            // or if the circles are separate. It implies no real intersection.
            return Ok(Vec::new());
        }
        let y = y_sq.sqrt();

        // The intersection points in the rotated coordinate system are (x, y) and (x, -y).
        // We need to rotate them back to the original local coordinate system.
        // The rotation is defined by cos_theta = a / d and sin_theta = b / d.
        // [x'] = [ cos -sin ] [x]
        // [y'] = [ sin  cos ] [y]
        // x_new = x*cos - y*sin = x*(a/d) - y*(b/d)
        // y_new = x*sin + y*cos = x*(b/d) + y*(a/d)

        let p1_x = (x * a - y * b) / d;
        let p1_y = (x * b + y * a) / d;

        if y.abs() < tol.calculation() {
            // One intersection point (the circles are tangent and we already calculated the point)
            Ok(vec![Point::new(p1_x, p1_y, 0.0)])
        } else {
            // Two distinct intersection points
            let p2_x = (x * a + y * b) / d;
            let p2_y = (x * b - y * a) / d;
            Ok(vec![
                Point::new(p1_x, p1_y, 0.0),
                Point::new(p2_x, p2_y, 0.0),
            ])
        }
    }
}

impl Curve for Arc {
    fn intersect_with_line(
        &self,
        other: &Line,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        let local_plane = self.containing_plane(tol);

        if other.is_parallel_with_plane(&local_plane, tol) {
            if local_plane.contains(&other.start_point, tol) {
                let local_line = other.transform(
                    &Matrix3d::transform_to_local(
                        &self.center_point,
                        &self.x_axis,
                        &self.y_axis,
                        tol
                    ),
                tol)?;

                let local_points = self.intersect_with_line_in_local(&local_line, extends, tol)?;
                let world_points: Result<Vec<Point>, BgcError> = local_points.iter().map(|p| {
                    p.transform(
                        &Matrix3d::transform_to_world(
                            &self.center_point,
                            &self.x_axis,
                            &self.y_axis,
                            tol
                        ),
                        tol
                    )
                }).collect();
                return world_points;
            }
            Ok(Vec::new())
        } else {
            let intersections = other.intersect_with_plane(&local_plane, extends, tol)?;
            if intersections.is_empty() {
                return Ok(Vec::new());
            }
            let intersection = intersections[0];
            if self.contains(&intersection, extends, tol) {
                Ok(vec![intersection])
            } else {
                Ok(Vec::new())
            }
        }
    }

    fn intersect_with_arc(
        &self,
        other: &Arc,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        let local_plane = self.containing_plane(tol);
        let other_plane = other.containing_plane(tol);

        if local_plane.is_parallel_to(&other_plane, tol) {
            if local_plane.contains(&other.center_point, tol) {
                // Co-planar case
                if !extends
                    && self.center_point.is_equal_to(&other.center_point, tol)
                    && (self.radius - other.radius).abs() <= tol.equal_point()
                {
                    let overlaps = self.contains(&other.start_point(), false, tol)
                        || self.contains(&other.end_point(), false, tol)
                        || other.contains(&self.start_point(), false, tol)
                        || other.contains(&self.end_point(), false, tol);
                    if !overlaps {
                        return Ok(Vec::new());
                    }
                    return Err(BgcError::InvalidInput);
                }

                let to_local = Matrix3d::transform_to_local(
                    &self.center_point,
                    &self.x_axis,
                    &self.y_axis,
                    tol
                );
                let local_other_center = other.center_point.transform(&to_local, tol)?;

                let local_points = self.intersect_with_circle_in_local(
                    &local_other_center,
                    other.radius,
                    tol
                )?;

                let to_world = Matrix3d::transform_to_world(
                    &self.center_point,
                    &self.x_axis,
                    &self.y_axis,
                    tol
                );

                let world_points: Vec<Point> = local_points
                    .iter()
                    .map(|p| p.transform(&to_world, tol))
                    .collect::<Result<Vec<Point>, _>>()?;

                let valid_points: Vec<Point> = world_points
                    .into_iter()
                    .filter(|p| {
                        extends || self.contains(p, false, tol) && other.contains(p, false, tol)
                    })
                    .collect();

                Ok(valid_points)
            } else {
                // Parallel, but not co-planar
                Ok(Vec::new())
            }
        } else {
            // Non-parallel planes intersect in a line.
            // The intersection of two circles on non-parallel planes can be at most two points.
            // These points lie on the intersection line of the two planes.
            let intersection_line = local_plane.intersect_with_plane(&other_plane, tol)?;

            // Find intersections of the first arc with the line
            let self_intersections = self.intersect_with_line(&intersection_line, true, tol)?;

            // Filter those points that also lie on the second arc
            let valid_points: Vec<Point> = self_intersections
                .into_iter()
                .filter(|p| other.contains(p, true, tol))
                .filter(|p| {
                    extends || self.contains(p, false, tol) && other.contains(p, false, tol)
                })
                .collect();

            Ok(valid_points)
        }
    }

    fn intersect_with_plane(
        &self,
        other: &Plane,
        extends: bool,
        tol: &Tolerance
    ) -> Result<Vec<Point>, BgcError> {
        if other.get_normal_vector(tol).length() < tol.equal_vector() {
            return Err(BgcError::InvalidInput);
        }

        let local_plane = self.containing_plane(tol);

        if local_plane.is_parallel_to(other, tol) {
            if other.contains(&self.center_point, tol) {
                return Err(BgcError::InvalidInput);
            }
            return Ok(Vec::new());
        }

        let intersection_line = local_plane.intersect_with_plane(other, tol)?;

        // Transform the intersection line to the arc's local coordinate system
        let to_local_mat = Matrix3d::transform_to_local(
            &self.center_point,
            &self.x_axis,
            &self.y_axis,
            tol,
        );
        let local_line = intersection_line.transform(&to_local_mat, tol)?;

        // Solve for the intersection of the local line and the circle equation x^2 + y^2 = r^2
        let start = local_line.start_point;
        let dir = local_line.direction(tol).normal(tol);

        let a = dir.x * dir.x + dir.y * dir.y;
        let b = 2.0 * (start.x * dir.x + start.y * dir.y);
        let c = start.x * start.x + start.y * start.y - self.radius * self.radius;

        let roots = match math::quadratic_equation(a, b, c, tol) {
            Ok(r) => r,
            Err(BgcError::MustBeNoNegative) => return Ok(Vec::new()),
            Err(e) => return Err(e),
        };

        // Calculate intersection points in the local coordinate system
        let p1_local = local_line.point_at_dist(roots.0, true, tol)?;
        let p2_local = local_line.point_at_dist(roots.1, true, tol)?;

        let mut local_points = vec![p1_local];
        if !p1_local.is_equal_to(&p2_local, tol) {
            local_points.push(p2_local);
        }

        // Transform intersection points back to the world coordinate system
        let to_world_mat = Matrix3d::transform_to_world(
            &self.center_point,
            &self.x_axis,
            &self.y_axis,
            tol,
        );
        let intersection_points: Result<Vec<Point>, BgcError> = local_points
            .iter()
            .map(|p| p.transform(&to_world_mat, tol))
            .collect();
        let intersection_points = intersection_points?;

        if extends {
            return Ok(intersection_points);
        }

        // Filter points to be within the arc's range
        let valid_points: Vec<Point> = intersection_points
            .into_iter()
            .filter(|p| self.contains(p, false, tol))
            .collect();

        Ok(valid_points)
    }
}

#[cfg(test)]
mod tests  {
    use super::*;

    #[test]
    fn arc_from() {
        let arc = Arc::from_three_points(
            &Point::new(-25.1550, -11.1966, 0.0),
            &Point::new(41.0084, 0.8494, 0.0),
            &Point::new(4.7497, 7.9195, 0.0),
            &Tolerance::default()
        );

        let Ok(arc) = arc else {
            panic!("error in arc_from: {:?}", arc.unwrap_err());
        };

        assert!(arc.center_point.is_equal_to(
            &Point::new(14.2467, -39.8864, 0.0),
            &Tolerance::default()
        ));
        assert!(arc.x_axis.is_equal_to(
            &Vector::new(-0.808404, 0.588628, 0.0),
            &Tolerance::default()
        ), "x_axis is {:?}", arc.x_axis);
        assert!(arc.y_axis.is_equal_to(
            &Vector::new(0.588628, 0.808404, 0.0),
            &Tolerance::default()
        ), "y_axis is {:?}", arc.y_axis);
        assert!((arc.radius - 48.7401).abs() < 0.0001);
        assert!((arc.start_angle - 0.0).abs() < 0.0001);
        assert!((arc.end_angle - 1.5227).abs() < 0.0001);
    }

    #[test]
    fn arc_from_three_points_collinear_fail() {
        // Three points on a line should fail to create an arc.
        let start_point = Point::new(0.0, 0.0, 0.0);
        let on_arc = Point::new(1.0, 0.0, 0.0);
        let end_point = Point::new(2.0, 0.0, 0.0);

        let result = Arc::from_three_points(
            &start_point,
            &end_point,
            &on_arc,
            &Tolerance::default()
        );

        assert!(result.is_err());
        assert_eq!(result.unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn arc_is_on() {
        let arc = Arc::from_three_points(
            &Point::new(45584.895199, 7078.244811, 0.0),
            &Point::new(60917.404770, 4381.865751, 0.0),
            &Point::new(64213.475424, 3403.635799, 0.0),
            &Tolerance::default()
        );
        let Ok(arc) = arc else {
            panic!("error in arc_is_on: {:?}", arc.unwrap_err());
        };

        assert!(arc.contains(
            &Point::new(50748.612270, 6499.672934, 0.0),
            false,
            &Tolerance::default()
        ));
    }

    #[test]
    fn arc_intersect_with_line() {
        let arc = Arc::from_three_points(
            &Point::new(-25.1550, -11.1966, 0.0),
            &Point::new(41.0084, 0.8494, 0.0),
            &Point::new(4.7497, 7.9195, 0.0),
            &Tolerance::default()
        );
        let Ok(arc) = arc else {
            panic!("error in arc_intersect_with_line: {:?}", arc.unwrap_err());
        };

        let line = Line::new(Point::new(30.0, 20.0, 0.0), Point::new(-5.0, -10.0, 0.0));

        let p = arc.intersect_with_line(&line, false, &Tolerance::default());

        let Ok(points) = p else {
            panic!("error in arc_intersect_with_line: {:?}", p.unwrap_err());
        };
        assert_eq!(points.len(), 1);
        assert!(points[0].is_equal_to(
            &Point::new(16.9110, 8.7808, 0.0),
            &Tolerance::default()
        ));
    }

    #[test]
    fn arc_intersect_with_line_two_points() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI, // Semicircle
        };
        let line = Line::new(Point::new(-10.0, 3.0, 0.0), Point::new(10.0, 3.0, 0.0));
        let tol = Tolerance::default();

        let result = arc.intersect_with_line(&line, false, &tol);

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
    fn arc_intersect_with_line_no_intersection() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Line is outside the circle
        let line = Line::new(Point::new(-10.0, 6.0, 0.0), Point::new(10.0, 6.0, 0.0));
        let tol = Tolerance::default();

        let result = arc.intersect_with_line(&line, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn arc_intersect_with_line_tangent() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let line = Line::new(Point::new(-10.0, 5.0, 0.0), Point::new(10.0, 5.0, 0.0));
        let tol = Tolerance::default();

        let result = arc.intersect_with_line(&line, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(0.0, 5.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected a tangent point, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_line_endpoint() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Line passes through the start point of the arc (5, 0, 0)
        let line = Line::new(Point::new(5.0, -5.0, 0.0), Point::new(5.0, 5.0, 0.0));
        let tol = Tolerance::default();

        let result = arc.intersect_with_line(&line, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected an intersection at the endpoint, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_line_extends() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // The line segment does not cross the arc, but its extension does.
        let line = Line::new(Point::new(6.0, 3.0, 0.0), Point::new(10.0, 3.0, 0.0));
        let tol = Tolerance::default();

        // Test with extends: false - should be no intersection
        let result_no_extends = arc.intersect_with_line(&line, false, &tol).unwrap();
        assert!(result_no_extends.is_empty());

        // Test with extends: true - should be two intersections
        let result_extends = arc.intersect_with_line(&line, true, &tol);
        match result_extends {
            Ok(points) => {
                 assert_eq!(points.len(), 2);
                let p1 = Point::new(4.0, 3.0, 0.0);
                let p2 = Point::new(-4.0, 3.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!(
                "Expected two intersection points with extend=true, but got error: {:?}",
                e
            ),
        }
    }

    #[test]
    fn arc_intersect_with_plane_one_point() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI, // Semicircle
        };
        let plane = Plane::from_point_and_normal(
            &Point::new(3.0, 0.0, 0.0),
            &Vector::new(1.0, 0.0, 0.0),
            &Tolerance::default()
        );
        let tol = Tolerance::default();

        let result = arc.intersect_with_plane(&plane, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(3.0, 4.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected one intersection point, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_plane_two_points() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0, // Full circle
        };
        let plane = Plane::from_point_and_normal(
            &Point::new(0.0, 3.0, 0.0),
            &Vector::new(0.0, 1.0, 0.0),
            &Tolerance::default()
        );
        let tol = Tolerance::default();

        let result = arc.intersect_with_plane(&plane, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 2);
                let p1 = Point::new(4.0, 3.0, 0.0);
                let p2 = Point::new(-4.0, 3.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!("Expected two intersection points, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_arc_two_points() {
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0, // Full circle
        };
        let arc2 = Arc {
            center_point: Point::new(6.0, 0.0, 0.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0, // Full circle
        };
        let tol = Tolerance::default();

        let result = arc1.intersect_with_arc(&arc2, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 2);
                let p1 = Point::new(3.0, 4.0, 0.0);
                let p2 = Point::new(3.0, -4.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!("Expected two intersection points, but got error: {:?}", e),
        }
    }

    #[test]
    fn intersect_with_circle_in_local_two_points() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::new(6.0, 0.0, 0.0);
        let other_radius = 5.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 2);
                let p1 = Point::new(3.0, 4.0, 0.0);
                let p2 = Point::new(3.0, -4.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            }
            Err(e) => panic!("Expected two intersection points, but got error: {:?}", e),
        }
    }

    #[test]
    fn intersect_with_circle_in_local_one_point_tangent() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::new(10.0, 0.0, 0.0);
        let other_radius = 5.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
            }
            Err(e) => panic!("Expected one tangent point, but got error: {:?}", e),
        }
    }

    #[test]
    fn intersect_with_circle_in_local_no_intersection_apart() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::new(11.0, 0.0, 0.0);
        let other_radius = 5.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn intersect_with_circle_in_local_no_intersection_inside() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 10.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::new(2.0, 0.0, 0.0);
        let other_radius = 5.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn intersect_with_circle_in_local_concentric_no_intersection() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::origin();
        let other_radius = 10.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn intersect_with_circle_in_local_coincident_error() {
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let other_center = Point::origin();
        let other_radius = 5.0;
        let tol = Tolerance::default();

        let result = arc.intersect_with_circle_in_local(&other_center, other_radius, &tol);
        assert!(result.is_err());
        assert_eq!(result.unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn arc_intersect_with_arc_tangent() {
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0, // Full circle
        };
        let arc2 = Arc {
            center_point: Point::new(10.0, 0.0, 0.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0, // Full circle
        };
        let tol = Tolerance::default();

        let result = arc1.intersect_with_arc(&arc2, false, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
            },
            Err(e) => panic!("Expected one tangent point, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_arc_no_intersection_apart() {
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let arc2 = Arc {
            center_point: Point::new(11.0, 0.0, 0.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let tol = Tolerance::default();

        let result = arc1.intersect_with_arc(&arc2, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn arc_intersect_with_arc_no_intersection_inside() {
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 10.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let arc2 = Arc {
            center_point: Point::new(2.0, 0.0, 0.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let tol = Tolerance::default();

        let result = arc1.intersect_with_arc(&arc2, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn arc_intersect_with_arc_non_coplanar() {
        let tol = Tolerance::default();
        // Arc1 on XY plane
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        // Arc2 on XZ plane
        let arc2 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::z_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };

        let result = arc1.intersect_with_arc(&arc2, true, &tol);

        match result {
            Ok(points) => {
                assert_eq!(points.len(), 2);
                let p1 = Point::new(5.0, 0.0, 0.0);
                let p2 = Point::new(-5.0, 0.0, 0.0);
                assert!(points.iter().any(|p| p.is_equal_to(&p1, &tol)));
                assert!(points.iter().any(|p| p.is_equal_to(&p2, &tol)));
            },
            Err(e) => panic!("Expected two intersection points, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_arc_parallel_non_coplanar() {
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        // Same plane orientation, but shifted on Z axis
        let arc2 = Arc {
            center_point: Point::new(0.0, 0.0, 1.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        let tol = Tolerance::default();

        let result = arc1.intersect_with_arc(&arc2, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn arc_intersect_with_arc_not_in_range() {
        // Two arcs on the same circle, but their segments don't overlap
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0, // 0 to 90 degrees
            end_angle: std::f64::consts::PI / 2.0,
        };
        let arc2 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: std::f64::consts::PI, // 180 to 270 degrees
            end_angle: std::f64::consts::PI * 1.5,
        };
        let tol = Tolerance::default();

        // With extends=false, should not intersect
        let result = arc1.intersect_with_arc(&arc2, false, &tol).unwrap();
        assert!(result.is_empty());

        // With extends=true, it should still fail because they are coincident.
        let result_extends = arc1.intersect_with_arc(&arc2, true, &tol);
        assert_eq!(result_extends.unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn arc_closest_point() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: std::f64::consts::FRAC_PI_4, // 45 degrees
            end_angle: std::f64::consts::PI * 0.75,   // 135 degrees
        };

        // Case 1: Point is radially outward from a point on the arc.
        let p1 = Point::new(0.0, 10.0, 0.0); // Directly above the arc's top point
        let closest1 = arc.closest_point(&p1, false, &tol).unwrap();
        assert!(closest1.is_equal_to(&Point::new(0.0, 5.0, 0.0), &tol));

        // Case 2: Point is off the arc, extends=false, closer to end point.
        let p2 = Point::new(-10.0, 0.0, 0.0);
        let closest2 = arc.closest_point(&p2, false, &tol).unwrap();
        assert!(closest2.is_equal_to(&arc.end_point(), &tol));

        // Case 3: Point is off the arc, extends=false, closer to start point.
        let p3 = Point::new(10.0, 0.0, 0.0);
        let closest3 = arc.closest_point(&p3, false, &tol).unwrap();
        assert!(closest3.is_equal_to(&arc.start_point(), &tol));

        // Case 4: Point is off the arc, extends=true. Should project to the full circle.
        let p4 = Point::new(10.0, 0.0, 0.0);
        let closest4 = arc.closest_point(&p4, true, &tol).unwrap();
        assert!(closest4.is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));

        // Case 5: Point is the center of the arc. Should return the start point.
        let p5 = arc.center_point;
        let closest5 = arc.closest_point(&p5, false, &tol).unwrap();
        assert!(closest5.is_equal_to(&arc.start_point(), &tol));
    }

    #[test]
    fn arc_intersect_with_line_non_coplanar() {
        let tol = Tolerance::default();
        // Arc on the XY plane
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI, // Semicircle in upper Y half
        };

        // Case 1: Line is parallel to the arc's plane, but not in it. Should not intersect.
        let line1 = Line::new(Point::new(-10.0, 3.0, 1.0), Point::new(10.0, 3.0, 1.0));
        let result1 = arc.intersect_with_line(&line1, false, &tol).unwrap();
        assert!(result1.is_empty());

        // Case 2: Line pierces the plane at a point ON the arc.
        let line2 = Line::new(Point::new(3.0, 4.0, -1.0), Point::new(3.0, 4.0, 1.0));
        let result2 = arc.intersect_with_line(&line2, false, &tol);
        match result2 {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(3.0, 4.0, 0.0), &tol));
            }
            Err(e) => panic!("Expected one intersection point, but got error: {:?}", e),
        }

        // Case 3: Line pierces the plane at a point NOT on the arc (but on the circle).
        let line3 = Line::new(Point::new(3.0, -4.0, -1.0), Point::new(3.0, -4.0, 1.0));
        let result3 = arc.intersect_with_line(&line3, false, &tol).unwrap();
        assert!(result3.is_empty());

        // Case 4: Same as Case 3, but with extends = true for the arc. Should intersect.
        let result4 = arc.intersect_with_line(&line3, true, &tol);
         match result4 {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(3.0, -4.0, 0.0), &tol));
            }
            Err(e) => panic!("Expected one intersection point, but got error: {:?}", e),
        }
    }

    #[test]
    fn arc_extreme_scale_large() {
        let tol = Tolerance::default();
        // Earth scale arc (radius 10^8)
        let radius = 1.0e8;
        let start = Point::new(radius, 0.0, 0.0);
        let end = Point::new(0.0, radius, 0.0);
        let on_arc = Point::new(
            radius * std::f64::consts::FRAC_PI_4.cos(),
            radius * std::f64::consts::FRAC_PI_4.sin(),
            0.0
        );

        let arc = Arc::from_three_points(&start, &end, &on_arc, &tol);
        let Ok(arc) = arc else {
            panic!("Failed to create large arc: {:?}", arc.unwrap_err());
        };

        // For extremely large scale (10^8), absolute precision limit of f64 operations
        // means errors around ~0.02 can accumulate. We use a larger absolute tolerance (1.0).
        assert!(arc.center_point.distance_to(&Point::origin()) < 1.0);
        assert!((arc.radius - radius).abs() < 1.0);

        // Test closest_point
        let p_outside = Point::new(radius + 10.0, 0.0, 0.0);
        let closest = arc.closest_point(&p_outside, false, &tol).unwrap();
        assert!(closest.distance_to(&start) < 1.0);

        // Test intersection with a line
        let line = Line::new(
            Point::new(-radius, radius / 2.0, 0.0),
            Point::new(radius, radius / 2.0, 0.0)
        );
        let intersections = arc.intersect_with_line(&line, false, &tol).unwrap();
        assert_eq!(intersections.len(), 1); // Should only have 1 in the [0, PI/2] arc range
        let expected_x = (radius * radius - (radius / 2.0) * (radius / 2.0)).sqrt();
        assert!(intersections[0].distance_to(&Point::new(expected_x, radius / 2.0, 0.0)) < 1.0);
    }

    #[test]
    fn arc_extreme_scale_tiny() {
        let mut tol = Tolerance::default();
        // Tiny scale (radius 10^-8) - needs custom tighter tolerances
        tol.set_equal_point(1.0e-11);
        tol.set_equal_vector(1.0e-11);
        tol.set_calculation(1.0e-11);

        let radius = 1.0e-8;
        let start = Point::new(radius, 0.0, 0.0);
        let end = Point::new(0.0, radius, 0.0);
        let on_arc = Point::new(
            radius * std::f64::consts::FRAC_PI_4.cos(),
            radius * std::f64::consts::FRAC_PI_4.sin(),
            0.0
        );

        let arc = Arc::from_three_points(&start, &end, &on_arc, &tol);
        let Ok(arc) = arc else {
            panic!("Failed to create tiny arc: {:?}", arc.unwrap_err());
        };

        assert!(arc.center_point.is_equal_to(&Point::origin(), &tol));
        assert!((arc.radius - radius).abs() < tol.equal_point());

        // Test closest_point
        let p_outside = Point::new(radius + 1.0e-9, 0.0, 0.0);
        let closest = arc.closest_point(&p_outside, false, &tol).unwrap();
        assert!(closest.is_equal_to(&start, &tol));
    }

    #[test]
    fn arc_very_distant_center() {
        let tol = Tolerance::default();
        // Center at 10^7
        let center = Point::new(1.0e7, 1.0e7, 1.0e7);
        let radius = 5.0;
        let start = center + Vector::new(radius, 0.0, 0.0);
        let end = center + Vector::new(0.0, radius, 0.0);
        let on_arc = center + Vector::new(
            radius * std::f64::consts::FRAC_PI_4.cos(),
            radius * std::f64::consts::FRAC_PI_4.sin(),
            0.0
        );

        let arc = Arc::from_three_points(&start, &end, &on_arc, &tol);
        let Ok(arc) = arc else {
            panic!("Failed to create distant arc: {:?}", arc.unwrap_err());
        };

        assert!(arc.center_point.is_equal_to(&center, &tol));
        assert!((arc.radius - radius).abs() < tol.equal_point());

        // Test closest_point
        let p_outside = start + Vector::new(1.0, 0.0, 0.0);
        let closest = arc.closest_point(&p_outside, false, &tol).unwrap();
        assert!(closest.is_equal_to(&start, &tol));
    }

    #[test]
    fn arc_near_tangent_line_intersection() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };

        // Line is slightly outside the circle by 1e-8 (tangent is y=5.0)
        let line_outside = Line::new(
            Point::new(-10.0, 5.0 + 1.0e-8, 0.0),
            Point::new(10.0, 5.0 + 1.0e-8, 0.0)
        );

        // Since 1e-8 is within tolerance, it should be detected as tangent and return 1 point
        // (or 2 extremely close points merged)
        let result = arc.intersect_with_line(&line_outside, false, &tol);
        match result {
            Ok(points) => {
                assert!(points.len() == 1 || points.len() == 2);
                for p in points {
                    assert!((p.y - 5.0).abs() < tol.equal_point());
                    assert!(p.x.abs() < 1.0e-3);
                }
            }
            Err(e) => panic!("Expected tangent intersection for near-tangent line, got: {:?}", e),
        }
    }

    #[test]
    fn arc_near_tangent_arc_intersection() {
        let tol = Tolerance::default();
        let arc1 = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };
        // Center is at 10.0 + 1e-8, so they overlap by -1e-8.
        let arc2 = Arc {
            center_point: Point::new(10.0 + 1.0e-8, 0.0, 0.0),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI * 2.0,
        };

        let result = arc1.intersect_with_arc(&arc2, false, &tol);
        match result {
            Ok(points) => {
                assert_eq!(points.len(), 1);
                assert!(points[0].is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
            }
            Err(e) => panic!("Expected tangent intersection for near-tangent arcs, got: {:?}", e),
        }
    }

    #[test]
    fn arc_intersect_with_plane_coplanar() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Plane is z = 0
        let plane = Plane { param_a: 0.0, param_b: 0.0, param_c: 1.0, param_d: 0.0 };

        let result = arc.intersect_with_plane(&plane, false, &tol);
        assert!(result.is_err());
        assert_eq!(result.unwrap_err(), BgcError::InvalidInput);
    }

    #[test]
    fn arc_intersect_with_plane_parallel() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Plane is z = 10
        let plane = Plane { param_a: 0.0, param_b: 0.0, param_c: 1.0, param_d: -10.0 };

        let result = arc.intersect_with_plane(&plane, false, &tol).unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn arc_intersect_with_plane_no_intersection() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Plane is x = 10 (outside circle)
        let plane_outside = Plane { param_a: 1.0, param_b: 0.0, param_c: 0.0, param_d: -10.0 };
        assert!(arc.intersect_with_plane(&plane_outside, false, &tol).unwrap().is_empty());

        // Plane is y = -3 (crosses circle, outside upper semicircle when extends = false)
        let plane_below = Plane { param_a: 0.0, param_b: 1.0, param_c: 0.0, param_d: 3.0 };
        assert!(arc.intersect_with_plane(&plane_below, false, &tol).unwrap().is_empty());
        assert_eq!(arc.intersect_with_plane(&plane_below, true, &tol).unwrap().len(), 2);
    }

    #[test]
    fn arc_intersect_with_plane_tangent() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Plane is y = 5
        let plane = Plane { param_a: 0.0, param_b: 1.0, param_c: 0.0, param_d: -5.0 };

        let result = arc.intersect_with_plane(&plane, false, &tol).unwrap();
        assert_eq!(result.len(), 1);
        assert!(result[0].is_equal_to(&Point::new(0.0, 5.0, 0.0), &tol));
    }

    #[test]
    fn arc_intersect_with_plane_extreme_scale() {
        let tol = Tolerance::default();
        let arc = Arc {
            center_point: Point::origin(),
            x_axis: Vector::x_axis(),
            y_axis: Vector::y_axis(),
            radius: 1.0e8,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        // Plane is x = 5e7
        let plane = Plane { param_a: 1.0, param_b: 0.0, param_c: 0.0, param_d: -5.0e7 };

        let result = arc.intersect_with_plane(&plane, false, &tol).unwrap();
        assert_eq!(result.len(), 1);
        // x = 5e7, y = sqrt(1e16 - 25e14) = sqrt(97.5e14) = 9.87421077650148...e7
        let expected_y = (1.0e16_f64 - 25.0e14_f64).sqrt();
        assert!(result[0].is_equal_to(&Point::new(5.0e7, expected_y, 0.0), &tol));
    }

    #[test]
    fn test_arc_constructors() {
        let tol = Tolerance::default();
        let center = Point::origin();
        let normal = Vector::z_axis();

        // Arc::new
        let arc = Arc::new(center, 5.0, 0.0, std::f64::consts::PI, normal, &tol).unwrap();
        assert_eq!(arc.radius, 5.0);
        assert!(arc.start_point().is_equal_to(&Point::new(5.0, 0.0, 0.0), &tol));
        assert!(arc.end_point().is_equal_to(&Point::new(-5.0, 0.0, 0.0), &tol));

        // Arc::from_center_start_end
        let start = Point::new(5.0, 0.0, 0.0);
        let end = Point::new(0.0, 5.0, 0.0);
        let arc2 = Arc::from_center_start_end(&center, &start, &end, &normal, &tol).unwrap();
        assert_eq!(arc2.radius, 5.0);
        assert!(arc2.start_point().is_equal_to(&start, &tol));
        assert!(arc2.end_point().is_equal_to(&end, &tol));
    }
}
