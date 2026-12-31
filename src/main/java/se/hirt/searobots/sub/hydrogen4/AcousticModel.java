package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.CurrentField;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.Vec2;

import java.util.List;
import java.util.Locale;

/**
 * Acoustic propagation, cavitation speed bounds, thermocline masking, and terrain cover logic.
 */
final class AcousticModel {

	static final double AMBIENT_NOISE_DB = 55.0;
	static final double SUB_HYDROPHONE_OFFSET_DB = 35.0;
	static final double BAFFLE_HALF_ARC_RAD = Math.toRadians(130.0);

	private AcousticModel() {
	}

	static double cavitationSpeedAtDepth(double depthZ) {
		return 5.0 + Math.max(0.0, -depthZ) * 0.02;
	}

	/**
	 * Maximum throttle before cavitation noise begins at {@code depthZ} (assuming steady speed
	 * {@code v = maxSubSpeed * sqrt(throttle)}).
	 */
	static double quietMaxSpeed(double depthZ, double maxSubSpeed) {
		return Math.min(maxSubSpeed, cavitationSpeedAtDepth(depthZ) * 0.96);
	}

	static double estimateOwnSourceLevelDb(
		double speed, double depthZ, boolean clutchEngaged, double commandedThrottle, int hp, int maxHp) {
		double sl = 90.0;
		if (!clutchEngaged && Math.abs(commandedThrottle) < 0.01) {
			sl -= 15.0;
		}
		double absSpeed = Math.abs(speed);
		sl += 2.0 * absSpeed;
		double cav = cavitationSpeedAtDepth(depthZ);
		if (absSpeed > cav) {
			sl += 15.0 * Math.min(1.0, (absSpeed - cav) / cav);
		}
		if (depthZ > -50.0) {
			sl += 5.0 * (1.0 + depthZ / 50.0);
		}
		if (maxHp > 0 && hp < maxHp) {
			sl += (1.0 - (double) hp / maxHp) * 10.0;
		}
		return sl;
	}

	static double estimateSelfNoiseFloorDb(double ownSourceLevelDb) {
		return Math.max(AMBIENT_NOISE_DB, ownSourceLevelDb - SUB_HYDROPHONE_OFFSET_DB);
	}

	static boolean isInBaffles(double heading, double targetBearing) {
		return Math.abs(Hydrogen4Math.angleDiff(heading, targetBearing)) > BAFFLE_HALF_ARC_RAD;
	}

	/**
	 * Computes thermocline acoustic loss (or -2 dB same-side waveguide bonus per layer) between two
	 * depths.
	 */
	static double thermoclineLossDb(double z1, double z2, List<ThermalLayer> layers) {
		if (layers == null || layers.isEmpty()) {
			return 0.0;
		}
		double total = 0.0;
		for (ThermalLayer layer : layers) {
			double top = layer.top();
			double bottom = layer.bottom();
			boolean a1 = z1 > top;
			boolean b1 = z1 < bottom;
			boolean a2 = z2 > top;
			boolean b2 = z2 < bottom;
			if ((a1 && a2) || (b1 && b2)) {
				total -= 2.0;
			} else {
				double maxPen = Hydrogen4Math.clamp(3.0 + 0.5 * layer.gradient(), 5.0, 12.0);
				if (a1 != a2 && b1 != b2) {
					total += maxPen;
				} else if (layer.thickness() < 1.0) {
					total += maxPen;
				} else {
					double c1 = Hydrogen4Math.clamp(z1, bottom, top);
					double c2 = Hydrogen4Math.clamp(z2, bottom, top);
					total += maxPen * (Math.abs(c1 - c2) / layer.thickness());
				}
			}
		}
		return total;
	}

	/**
	 * Estimates terrain occlusion dB between two 3D points. Also sets {@code outFirstWallDist[0]}
	 * if supplied to the distance where severe ridge/island occlusion begins.
	 */
	static double terrainOcclusionDb(
		TerrainMap terrain, double x1, double y1, double z1, double x2, double y2, double z2,
		double[] outOpaqueRange) {
		double dx = x2 - x1;
		double dy = y2 - y1;
		double dist = Math.hypot(dx, dy);
		if (dist < 20.0) {
			return 0.0;
		}
		double step = Math.max(10.0, terrain.getCellSize());
		int samples = Math.max(2, (int) Math.ceil(dist / step));
		double totalDb = 0.0;
		double opaqueAt = Double.POSITIVE_INFINITY;
		for (int i = 1; i < samples; i++) {
			double t = (double) i / samples;
			double sx = x1 + dx * t;
			double sy = y1 + dy * t;
			double lineZ = z1 + (z2 - z1) * t;
			double floor = terrain.elevationAt(sx, sy);
			if (floor > lineZ) {
				double excess = floor - lineZ;
				if (floor >= 0.0) {
					totalDb += 30.0 * (step / 10.0);
				} else {
					totalDb += 15.0 * (step / 10.0) * Math.min(excess / 50.0, 1.0);
				}
				if (totalDb >= 45.0 && opaqueAt == Double.POSITIVE_INFINITY) {
					opaqueAt = dist * t;
				}
			}
		}
		if (outOpaqueRange != null && outOpaqueRange.length > 0) {
			outOpaqueRange[0] = opaqueAt;
		}
		return totalDb;
	}

	/**
	 * Scans along a bearing from {@code (x, y, z)} up to {@code maxRange} to find where an island
	 * or high seabed ridge blocks passive/active sonar.
	 */
	static double maxUnoccludedRange(
		TerrainMap terrain, BattleArea area, double x, double y, double z, double bearing, double maxRange) {
		double sinB = Math.sin(bearing);
		double cosB = Math.cos(bearing);
		double totalDb = 0.0;
		double step = 25.0;
		double limit = maxRange;
		// Test acoustic path in upper-mid water column so coastal slopes right near a shallow own-ship
		// position don't artificially clip long-range detections down below minimum firing range.
		double rayZ = Hydrogen4Math.clamp(z, -160.0, -32.0);
		for (double r = 50.0; r <= maxRange; r += step) {
			double wx = x + sinB * r;
			double wy = y + cosB * r;
			if (!area.contains(wx, wy)) {
				return Math.max(200.0, r - step);
			}
			double floor = terrain.elevationAt(wx, wy);
			if (floor >= -2.0) {
				totalDb += 30.0 * (step / 10.0);
			} else if (floor > rayZ + 12.0) {
				totalDb += 15.0 * (step / 10.0) * Math.min((floor - (rayZ + 12.0)) / 50.0, 1.0);
			}
			if (totalDb > 55.0) {
				return Math.max(480.0, r);
			}
		}
		return limit;
	}

	/**
	 * Chooses an optimal operating depth balancing cavitation headroom and thermocline masking.
	 */
	static double chooseTacticalDepth(
		double localFloor, double enemyZ, boolean hideFromEnemy, List<ThermalLayer> layers,
		double minClearance, double ratedDepth) {
		double minSafe = Math.max(localFloor + minClearance, ratedDepth + 15.0);
		// Operate mid-deep (-115m..-195m) so speed is high (~8.5 m/s) without diving below -200m seabed ridges
		double ceiling = minSafe < -175.0 ? -125.0 : (minSafe < -130.0 ? -105.0 : -45.0);
		if (minSafe >= ceiling) {
			return Hydrogen4Math.clamp(localFloor + minClearance, ratedDepth + 5.0, -28.0);
		}
		double bestDepth = Hydrogen4Math.clamp(-185.0, minSafe, ceiling);
		double bestScore = Double.NEGATIVE_INFINITY;

		for (double z = ceiling; z >= minSafe; z -= 25.0) {
			double score = 0.0;
			// Reward non-cavitating depth headroom up to ~200m without burying sonar rays under rolling -200m ridges
			score += Math.min(-z, 210.0) * 0.068;
			if (!hideFromEnemy && z < -205.0) {
				score -= (-z - 205.0) * 0.12;
			}
			if (layers != null && !layers.isEmpty()) {
				double refEnemyZ = Double.isFinite(enemyZ) ? enemyZ : -140.0;
				double tl = thermoclineLossDb(z, refEnemyZ, layers);
				score += hideFromEnemy ? tl * 0.90 : -tl * 1.65;
			}
			// Prefer comfortable headroom above sea floor and well above rated depth
			double floorMargin = z - localFloor;
			if (floorMargin < 65.0) {
				score -= (65.0 - floorMargin) * 0.18;
			}
			if (z < ratedDepth + 35.0) {
				score -= (ratedDepth + 35.0 - z) * 0.45;
			}
			if (score > bestScore) {
				bestScore = score;
				bestDepth = z;
			}
		}
		return bestDepth;
	}

	/**
	 * Finds a safe deep-water shelter point nearby where an island or tall ridge blocks the path
	 * from an incoming torpedo threat. Returns {@code null} if no suitable terrain mask is nearby.
	 */
	static double[] findTerrainCover(
		TerrainMap terrain, BattleArea area, double sx, double sy, double sz, double threatBearing,
		double threatDistEst) {
		double maxCoverSearch = Math.min(1350.0, Math.max(450.0, threatDistEst * 0.45));
		double estThreatX = sx + Math.sin(threatBearing) * Math.min(threatDistEst, 2500.0);
		double estThreatY = sy + Math.cos(threatBearing) * Math.min(threatDistEst, 2500.0);

		double bestX = Double.NaN;
		double bestY = Double.NaN;
		double bestZ = -200.0;
		double bestScore = 40.0; // require meaningful occlusion

		for (int i = 0; i < 16; i++) {
			double angle = i * (Hydrogen4Math.TWO_PI / 16.0);
			// Don't swim straight toward the incoming torpedo unless masking immediately
			double relToThreat = Math.abs(Hydrogen4Math.angleDiff(angle, threatBearing));
			if (relToThreat < Math.toRadians(35.0)) {
				continue;
			}
			for (double d = 350.0; d <= maxCoverSearch; d += 250.0) {
				double cx = sx + Math.sin(angle) * d;
				double cy = sy + Math.cos(angle) * d;
				if (area.distanceToBoundary(cx, cy) < 600.0) {
					continue;
				}
				double coverFloor = terrain.elevationAt(cx, cy);
				if (coverFloor > -95.0) {
					continue; // shelter spot itself must be safely navigable
				}
				double hideZ = Math.max(coverFloor + 32.0, -340.0);
				double occ = terrainOcclusionDb(terrain, estThreatX, estThreatY, Math.min(sz, -140.0), cx, cy, hideZ,
						null);
				if (occ < 45.0) {
					continue;
				}
				// Ensure the route to (cx, cy) isn't blocked by shallow ground
				if (pathBlockedByShallow(terrain, sx, sy, cx, cy, -55.0)) {
					continue;
				}
				double score = occ - d * 0.04;
				if (score > bestScore) {
					bestScore = score;
					bestX = cx;
					bestY = cy;
					bestZ = hideZ;
				}
			}
		}
		return Double.isFinite(bestX) ? new double[] {bestX, bestY, bestZ} : null;
	}

	static boolean pathBlockedByShallow(
		TerrainMap terrain, double x1, double y1, double x2, double y2, double minAllowableFloor) {
		double dist = Hydrogen4Math.dist2D(x1, y1, x2, y2);
		int steps = Math.max(2, (int) Math.ceil(dist / 35.0));
		for (int i = 1; i <= steps; i++) {
			double t = (double) i / steps;
			double f = terrain.elevationAt(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t);
			if (f > minAllowableFloor) {
				return true;
			}
		}
		return false;
	}

	static String encodeCurrents(CurrentField field) {
		if (field == null || field.bands().isEmpty()) {
			return "";
		}
		var sb = new StringBuilder();
		for (CurrentField.CurrentBand b : field.bands()) {
			if (!sb.isEmpty()) {
				sb.append(';');
			}
			sb.append(String.format(Locale.ROOT, "%.0f,%.0f,%.3f,%.3f", b.minZ(), b.maxZ(), b.current().x(),
					b.current().y()));
		}
		return sb.toString();
	}

	static CurrentField decodeCurrents(String encoded) {
		if (encoded == null || encoded.isBlank()) {
			return new CurrentField(List.of());
		}
		String[] items = encoded.split(";");
		var bands = new java.util.ArrayList<CurrentField.CurrentBand>(items.length);
		for (String item : items) {
			String[] f = item.split(",");
			if (f.length == 4) {
				try {
					double minZ = Double.parseDouble(f[0]);
					double maxZ = Double.parseDouble(f[1]);
					double cx = Double.parseDouble(f[2]);
					double cy = Double.parseDouble(f[3]);
					bands.add(new CurrentField.CurrentBand(minZ, maxZ, new Vec2(cx, cy)));
				} catch (NumberFormatException ignored) {
				}
			}
		}
		return new CurrentField(List.copyOf(bands));
	}
}
