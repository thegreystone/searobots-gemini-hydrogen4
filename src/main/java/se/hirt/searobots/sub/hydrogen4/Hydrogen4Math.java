package se.hirt.searobots.sub.hydrogen4;

/**
 * Pure clean-room geometry, angle, and intercept math helpers for Gemini Hydrogen 4.
 */
final class Hydrogen4Math {

	static final double TWO_PI = 2.0 * Math.PI;

	private Hydrogen4Math() {
	}

	static double normalizeAngle(double radians) {
		double r = radians % TWO_PI;
		return r < 0.0 ? r + TWO_PI : r;
	}

	/**
	 * Shortest signed angle from {@code from} to {@code to} in {@code [-pi, pi]}.
	 */
	static double angleDiff(double from, double to) {
		double diff = (to - from) % TWO_PI;
		if (diff > Math.PI) {
			diff -= TWO_PI;
		} else if (diff < -Math.PI) {
			diff += TWO_PI;
		}
		return diff;
	}

	static double bearing(double fromX, double fromY, double toX, double toY) {
		return normalizeAngle(Math.atan2(toX - fromX, toY - fromY));
	}

	static double dist2D(double x1, double y1, double x2, double y2) {
		return Math.hypot(x2 - x1, y2 - y1);
	}

	static double dist3D(double x1, double y1, double z1, double x2, double y2, double z2) {
		double dx = x2 - x1;
		double dy = y2 - y1;
		double dz = z2 - z1;
		return Math.sqrt(dx * dx + dy * dy + dz * dz);
	}

	static double clamp(double value, double min, double max) {
		return Math.max(min, Math.min(max, value));
	}

	/**
	 * Solves the quadratic intercept equation {@code |P + V*t| = s*t} for the earliest positive
	 * intercept time {@code t}. Falls back gracefully when the target outruns the interceptor.
	 */
	static double solveInterceptTime(
		double relX, double relY, double targetVx, double targetVy, double interceptorSpeed) {
		double dist = Math.hypot(relX, relY);
		if (dist < 1.0) {
			return 0.0;
		}
		double speed = Math.max(interceptorSpeed, 4.0);
		double tvSq = targetVx * targetVx + targetVy * targetVy;
		double a = tvSq - speed * speed;
		double b = 2.0 * (relX * targetVx + relY * targetVy);
		double c = relX * relX + relY * relY;

		double t = Double.NaN;
		if (Math.abs(a) < 1e-6) {
			if (b < -1e-6) {
				t = -c / b;
			}
		} else {
			double disc = b * b - 4.0 * a * c;
			if (disc >= 0.0) {
				double sqrtDisc = Math.sqrt(disc);
				double t1 = (-b - sqrtDisc) / (2.0 * a);
				double t2 = (-b + sqrtDisc) / (2.0 * a);
				if (t1 > 0.0 && t2 > 0.0) {
					t = Math.min(t1, t2);
				} else if (t1 > 0.0) {
					t = t1;
				} else if (t2 > 0.0) {
					t = t2;
				}
			}
		}

		double maxReasonable = dist / Math.max(speed * 0.35, 3.0);
		if (!Double.isFinite(t) || t <= 0.0) {
			return maxReasonable;
		}
		return Math.min(t, maxReasonable);
	}

	/**
	 * Computes the water-relative heading needed so that {@code (waterSpeed * sin(h) + curX,
	 * waterSpeed * cos(h) + curY)} tracks along {@code desiredGroundBearing}.
	 */
	static double compensateCurrentHeading(
		double desiredGroundBearing, double waterSpeed, double curX, double curY) {
		if (waterSpeed < 1.2) {
			return desiredGroundBearing;
		}
		double sinB = Math.sin(desiredGroundBearing);
		double cosB = Math.cos(desiredGroundBearing);
		double ratio = clamp((curY * sinB - curX * cosB) / waterSpeed, -0.82, 0.82);
		return normalizeAngle(desiredGroundBearing + Math.asin(ratio));
	}

	/**
	 * Distance from point {@code p} to the infinite line starting at {@code a} along unit ray
	 * {@code bearing}, and forward projection {@code s} along that ray.
	 */
	static double crossRangeFromRay(double ax, double ay, double bearing, double px, double py) {
		double dx = px - ax;
		double dy = py - ay;
		double sinB = Math.sin(bearing);
		double cosB = Math.cos(bearing);
		return Math.abs(dx * cosB - dy * sinB);
	}

	static double alongRangeFromRay(double ax, double ay, double bearing, double px, double py) {
		double dx = px - ax;
		double dy = py - ay;
		return dx * Math.sin(bearing) + dy * Math.cos(bearing);
	}

	/**
	 * Conservative distance estimate from a torpedo bow to an estimated submarine ellipsoid center
	 * (for manual CPA near-miss detonation).
	 */
	static double approxHullDistance(
		double bowX, double bowY, double bowZ, double subX, double subY, double subZ, double subHeading) {
		double dx = bowX - subX;
		double dy = bowY - subY;
		double dz = bowZ - subZ;
		if (Double.isFinite(subHeading)) {
			double sinH = Math.sin(subHeading);
			double cosH = Math.cos(subHeading);
			double fwd = dx * sinH + dy * cosH;
			double right = dx * cosH - dy * sinH;
			double nx = Math.max(0.0, Math.abs(fwd) - 38.0);
			double ny = Math.max(0.0, Math.abs(right) - 5.5);
			double nz = Math.max(0.0, Math.abs(dz) - 4.5);
			return Math.sqrt(nx * nx + ny * ny + nz * nz);
		}
		// Unknown heading: conservative lower/upper spherical blend using beam/half-length
		double horiz = Math.hypot(dx, dy);
		double rad = Math.max(0.0, horiz - 18.0);
		double nz = Math.max(0.0, Math.abs(dz) - 5.0);
		return Math.hypot(rad, nz);
	}
}
