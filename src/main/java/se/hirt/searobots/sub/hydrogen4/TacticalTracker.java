package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec2;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * Fuses passive sonar bearings, engine TMA, active sonar echoes, explosion fixes, and incoming
 * torpedo threat kinematics into coherent tactical picture estimates.
 */
final class TacticalTracker {

	private static final double CONTACT_EXPIRE_S = 70.0;
	private static final int MAX_OUTBOUND_MEMORY = 16;

	record OwnLaunchRecord(double x, double y, double heading, double targetX, double targetY, long tick) {
	}

	record BearingSample(long tick, double ownX, double ownY, double bearing, double se) {
	}

	private final BattleArea battleArea;
	private final TerrainMap terrain;
	private final double maxSubSpeed;
	private final SonarTrack sonarTrack;
	private final List<OwnLaunchRecord> ownLaunches = new ArrayList<>();
	private final List<BearingSample> bearingHistory = new ArrayList<>();

	// Primary enemy submarine track state
	private boolean hasTrack;
	private double estX;
	private double estY;
	private double estZ = -180.0;
	private double estHeading = Double.NaN;
	private double estSpeed = -1.0;
	private double solutionQuality;
	private double uncertaintyRadius = 4000.0;
	private double secondsSinceContact = Double.POSITIVE_INFINITY;
	private double secondsSinceActiveFix = Double.POSITIVE_INFINITY;
	private double lastBearing = Double.NaN;
	private double lastSignalExcess = Double.NaN;
	private long lastEnemyPingTick = -100_000L;
	private long lastActiveFixTick = -100_000L;
	private double prevActiveFixX = Double.NaN;
	private double prevActiveFixY = Double.NaN;
	private double prevActiveFixZ = Double.NaN;
	private long prevActiveFixTick = -100_000L;
	private double activeVx = Double.NaN;
	private double activeVy = Double.NaN;
	private int consecutiveContactTicks;
	private int estimatedEnemyHp = 1000;

	// Torpedo threat tracking
	private boolean torpedoThreatActive;
	private double threatBearing = Double.NaN;
	private double threatBearingRate;
	private double prevThreatBearing = Double.NaN;
	private long prevThreatBearingTick = -1;
	private double threatSe = Double.NaN;
	private double prevThreatSe = Double.NaN;
	private double threatSeSlope;
	private double unpingedThreatSe = Double.NaN;
	private long lastUnpingedThreatTick = -100_000L;
	private double threatActiveRange = Double.NaN;
	private double prevThreatActiveRange = Double.NaN;
	private double threatActiveRangeRate = Double.NaN;
	private double threatDepth = Double.NaN;
	private long lastThreatTick = -100_000L;
	private long lastThreatActiveTick = -100_000L;
	private long lastDefensivePingTick = -100_000L;
	private long lastCountedDefPingTick = -100_000L;
	private int consecutiveClearDefPings;

	void noteDefensivePingIssued(long tick) {
		this.lastDefensivePingTick = tick;
	}

	TacticalTracker(MatchContext context) {
		this.battleArea = context.config().battleArea();
		this.terrain = context.terrain();
		this.maxSubSpeed = context.config().maxSubSpeed();
		this.estimatedEnemyHp = context.config().startingHp();
		this.sonarTrack = new SonarTrack(new SonarTrack.MotionModel(
				maxSubSpeed, 1.0, Math.toRadians(15.0), Math.max(2.0, maxSubSpeed * 0.2), Math.toRadians(28.0)));
	}

	void recordOwnLaunch(double x, double y, double heading, double targetX, double targetY, long tick) {
		ownLaunches.add(new OwnLaunchRecord(x, y, heading, targetX, targetY, tick));
		if (ownLaunches.size() > MAX_OUTBOUND_MEMORY) {
			ownLaunches.removeFirst();
		}
	}

	void update(SubmarineInput input) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		Vec3 pos = input.self().pose().position();
		double ownNoiseFloor = AcousticModel.estimateSelfNoiseFloorDb(
				AcousticModel.estimateOwnSourceLevelDb(input.self().surgeSpeed(), pos.z(), true,
						input.self().surgeSpeed() / maxSubSpeed, input.self().hp(), 1000));

		// Prune old outbound torpedo records after max fuel life (~310s)
		ownLaunches.removeIf(r -> tick - r.tick() > 15_500L);

		// 1. Process explosion events first (exact ground truth positions on detonations)
		for (ExplosionEvent ev : input.explosionEvents()) {
			double ex = pos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
			double ey = pos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();
			if (ev.ownTorpedo() && ev.submarineHit()) {
				estimatedEnemyHp = Math.max(0, estimatedEnemyHp - 500);
				sonarTrack.observePosition(new Vec2(ex, ey), new SonarTrack.Ellipse(45.0, 45.0, 0.0), estHeading,
						estSpeed, 0.90);
				lastActiveFixTick = tick;
			}
		}

		// 2. Select best enemy submarine contact (prefer active, then strong SUBMARINE/SURFACE_SHIP,
		//    then tentative UNKNOWN if it doesn't look like a torpedo)
		SonarContact bestSub = pickSubContact(input, pos, tick);
		if (bestSub != null) {
			consecutiveContactTicks++;
			lastBearing = bestSub.bearing();
			lastSignalExcess = bestSub.signalExcess();

			// Detect opponent active ping (passive SE spikes very high with tight bearing accuracy)
			if (!bestSub.isActive() && bestSub.signalExcess() > 55.0 && bestSub.bearingUncertainty() < 0.015) {
				lastEnemyPingTick = tick;
			}

			if (bestSub.isActive() && bestSub.range() > 0.0) {
				double fx = pos.x() + Math.sin(bestSub.bearing()) * bestSub.range();
				double fy = pos.y() + Math.cos(bestSub.bearing()) * bestSub.range();
				if (Double.isFinite(bestSub.estimatedDepth())) {
					estZ = bestSub.estimatedDepth();
				}
				if (prevActiveFixTick >= 0 && tick - prevActiveFixTick >= 150 && tick - prevActiveFixTick <= 1500) {
					double span = (tick - prevActiveFixTick) * dt;
					double vx = (fx - prevActiveFixX) / span;
					double vy = (fy - prevActiveFixY) / span;
					double spd = Math.hypot(vx, vy);
					if (spd <= maxSubSpeed * 1.15) {
						activeVx = Double.isFinite(activeVx) ? activeVx * 0.4 + vx * 0.6 : vx;
						activeVy = Double.isFinite(activeVy) ? activeVy * 0.4 + vy * 0.6 : vy;
					}
				}
				prevActiveFixX = fx;
				prevActiveFixY = fy;
				prevActiveFixZ = estZ;
				prevActiveFixTick = tick;
				lastActiveFixTick = tick;
			} else if (tick % 25 == 0) {
				bearingHistory.add(new BearingSample(tick, pos.x(), pos.y(), bestSub.bearing(), bestSub.signalExcess()));
				if (bearingHistory.size() > 120) {
					bearingHistory.removeFirst();
				}
			}
		} else {
			consecutiveContactTicks = 0;
		}

		SonarTrack.Estimate est = sonarTrack.update(pos, bestSub, dt).orElse(null);
		if (est != null && est.secondsSinceContact() > CONTACT_EXPIRE_S) {
			sonarTrack.reset();
			est = null;
		}

		if (est != null) {
			hasTrack = true;
			estX = est.x();
			estY = est.y();
			secondsSinceContact = est.secondsSinceContact();
			secondsSinceActiveFix = (tick - lastActiveFixTick) * dt;
			solutionQuality = est.solutionQuality();
			uncertaintyRadius = est.uncertainty().uncertaintyRadius();

			// Prefer our active two-ping velocity if recent and engine heading is NaN
			if (Double.isFinite(est.estimatedHeading()) && est.estimatedSpeed() >= 0.0) {
				estHeading = est.estimatedHeading();
				estSpeed = est.estimatedSpeed();
			} else if (Double.isFinite(activeVx) && (tick - prevActiveFixTick) < 1200) {
				double spd = Math.hypot(activeVx, activeVy);
				estSpeed = spd;
				estHeading = spd > 1.2 ? Hydrogen4Math.normalizeAngle(Math.atan2(activeVx, activeVy)) : Double.NaN;
			} else if (bestSub != null && bestSub.estimatedSpeed() >= 0.0) {
				estSpeed = bestSub.estimatedSpeed();
				estHeading = Double.NaN;
			}

			// Clip impossible ranges beyond battle area or opaque landmass walls along the bearing
			double bearingFromOwn = Hydrogen4Math.bearing(pos.x(), pos.y(), estX, estY);
			double rawHorizDist = Hydrogen4Math.dist2D(pos.x(), pos.y(), estX, estY);
			double maxPossible = AcousticModel.maxUnoccludedRange(terrain, battleArea, pos.x(), pos.y(), pos.z(),
					bearingFromOwn, 14_000.0);
			if (secondsSinceActiveFix > 5.0 && maxPossible >= 500.0 && rawHorizDist > maxPossible + 150.0) {
				double clampedDist = Math.max(480.0, maxPossible * 0.90);
				estX = pos.x() + Math.sin(bearingFromOwn) * clampedDist;
				estY = pos.y() + Math.cos(bearingFromOwn) * clampedDist;
			}
		} else {
			hasTrack = false;
			secondsSinceContact = Double.POSITIVE_INFINITY;
			secondsSinceActiveFix = (tick - lastActiveFixTick) * dt;
			solutionQuality = 0.0;
			uncertaintyRadius = 5000.0;
			if ((tick - lastEnemyPingTick) > 2500L && bestSub == null) {
				// Expire stale bearing-only cue after 50s without detection
				if ((tick - Math.max(lastEnemyPingTick, 0)) > 2500L) {
					lastBearing = Double.NaN;
				}
			}
		}

		// 3. Process incoming torpedo threats
		updateTorpedoThreat(input, pos, tick, dt, ownNoiseFloor);
	}

	private SonarContact pickSubContact(SubmarineInput input, Vec3 pos, long tick) {
		SonarContact bestActive = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			if (bestActive == null || c.signalExcess() > bestActive.signalExcess()) {
				bestActive = c;
			}
		}
		if (bestActive != null) {
			return bestActive;
		}

		SonarContact bestPassive = null;
		SonarContact bestUnknown = null;
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			if (c.classification() == SonarContact.Classification.UNKNOWN) {
				// Ignore faint unknown if it aligns with a fresh outbound torpedo
				if (!matchesOutboundLaunch(pos, c.bearing(), tick, c.signalExcess())
						&& (bestUnknown == null || c.signalExcess() > bestUnknown.signalExcess())) {
					bestUnknown = c;
				}
				continue;
			}
			if (bestPassive == null || c.signalExcess() > bestPassive.signalExcess()) {
				bestPassive = c;
			}
		}
		return bestPassive != null ? bestPassive : bestUnknown;
	}

	private void updateTorpedoThreat(SubmarineInput input, Vec3 pos, long tick, double dt, double ownNoiseFloor) {
		// Check active returns on torpedoes too — ignore outbound own torpedoes unless confirmed closing close!
		SonarContact bestActiveTorp = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO && c.range() > 0.0) {
				if (matchesOutboundActiveTorp(pos, c.bearing(), c.range(), tick)) {
					continue;
				}
				if (bestActiveTorp == null || c.range() < bestActiveTorp.range()) {
					bestActiveTorp = c;
				}
			}
		}

		SonarContact bestPassiveTorp = null;
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() != SonarContact.Classification.TORPEDO) {
				continue;
			}
			if (matchesOutboundLaunch(pos, c.bearing(), tick, c.signalExcess())) {
				continue;
			}
			if (bestPassiveTorp == null || c.signalExcess() > bestPassiveTorp.signalExcess()) {
				bestPassiveTorp = c;
			}
		}

		SonarContact chosen = bestActiveTorp != null ? bestActiveTorp : bestPassiveTorp;
		if (chosen != null) {
			torpedoThreatActive = true;
			lastThreatTick = tick;
			consecutiveClearDefPings = 0;
			double brg = chosen.bearing();
			if (prevThreatBearingTick >= 0 && tick > prevThreatBearingTick) {
				double span = (tick - prevThreatBearingTick) * dt;
				if (span <= 2.0) {
					double rate = Hydrogen4Math.angleDiff(prevThreatBearing, brg) / span;
					threatBearingRate = threatBearingRate * 0.7 + rate * 0.3;
				}
			}
			prevThreatBearing = brg;
			prevThreatBearingTick = tick;
			threatBearing = brg;

			if (!chosen.isActive()) {
				double se = chosen.signalExcess();
				// Active torpedo pings spike SL to 220 dB for 1 tick (typically > 65 dB or +12 dB jump);
				// track unpinged passive SE separately so 220 dB pings never fake close proximity.
				boolean isPingSpike = se >= 62.0 || (Double.isFinite(unpingedThreatSe) && se - unpingedThreatSe > 12.0);
				if (!isPingSpike) {
					unpingedThreatSe = se;
					lastUnpingedThreatTick = tick;
				}
				if (Double.isFinite(prevThreatSe) && !isPingSpike) {
					double slope = (se - prevThreatSe) / Math.max(dt, 0.02);
					threatSeSlope = threatSeSlope * 0.9 + slope * 0.1;
				}
				if (!isPingSpike) {
					prevThreatSe = se;
				}
				threatSe = se;
			}

			if (bestActiveTorp != null) {
				double r = bestActiveTorp.range();
				if (Double.isFinite(prevThreatActiveRange) && tick > lastThreatActiveTick) {
					double span = (tick - lastThreatActiveTick) * dt;
					if (span > 0.1 && span <= 15.0) {
						threatActiveRangeRate = (r - prevThreatActiveRange) / span;
					}
				}
				prevThreatActiveRange = r;
				threatActiveRange = r;
				lastThreatActiveTick = tick;
				if (Double.isFinite(bestActiveTorp.estimatedDepth())) {
					threatDepth = bestActiveTorp.estimatedDepth();
				}
			}
		} else {
			// Require TWO distinct post-silent active sonar sweeps (with baffle-clear weave) before dropping EVADE,
			// so thermocline/baffle dropouts never cause an early slow-down into an incoming silent torpedo.
			if (lastDefensivePingTick >= lastThreatTick + 300L
					&& lastDefensivePingTick > lastCountedDefPingTick
					&& tick >= lastDefensivePingTick + 2L) {
				consecutiveClearDefPings++;
				lastCountedDefPingTick = lastDefensivePingTick;
			}
			boolean verifiedClearByPings = consecutiveClearDefPings >= 2;
			if ((verifiedClearByPings && tick - lastThreatTick > 3000L) || tick - lastThreatTick > 5000L) {
				torpedoThreatActive = false;
				consecutiveClearDefPings = 0;
				lastCountedDefPingTick = -100_000L;
				threatBearing = Double.NaN;
				prevThreatBearing = Double.NaN;
				prevThreatBearingTick = -1;
				threatBearingRate = 0.0;
				threatSe = Double.NaN;
				prevThreatSe = Double.NaN;
				unpingedThreatSe = Double.NaN;
				lastUnpingedThreatTick = -100_000L;
				threatSeSlope = 0.0;
				threatActiveRange = Double.NaN;
				prevThreatActiveRange = Double.NaN;
				threatActiveRangeRate = Double.NaN;
				threatDepth = Double.NaN;
			}
		}
	}

	private record OutboundPrediction(double x, double y, double runSec, double searchExpand) {
	}

	private static OutboundPrediction predictOutbound(OwnLaunchRecord rec, long age) {
		double runSec = Math.max(0.0, age / 50.0 - 2.9);
		double pathBearing = Hydrogen4Math.bearing(rec.x(), rec.y(), rec.targetX(), rec.targetY());
		double totalPath = Hydrogen4Math.dist2D(rec.x(), rec.y(), rec.targetX(), rec.targetY());
		double rawTravel = 35.0 + runSec * 21.5;
		double travel = Math.min(totalPath, rawTravel);
		double predX = rec.x() + Math.sin(pathBearing) * travel;
		double predY = rec.y() + Math.cos(pathBearing) * travel;
		double searchExpand = Math.min(1600.0, Math.max(0.0, rawTravel - totalPath) * 0.72);
		return new OutboundPrediction(predX, predY, runSec, searchExpand);
	}

	private boolean matchesOutboundActiveTorp(Vec3 ownPos, double bearing, double range, long tick) {
		double tx = ownPos.x() + Math.sin(bearing) * range;
		double ty = ownPos.y() + Math.cos(bearing) * range;
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 0 || age > 15_500L) {
				continue;
			}
			if (age < 750L && range < 550.0
					&& Math.abs(Hydrogen4Math.angleDiff(rec.heading(), bearing)) < Math.toRadians(68.0)) {
				return true;
			}
			OutboundPrediction pred = predictOutbound(rec, age);
			double err = Hydrogen4Math.dist2D(tx, ty, pred.x(), pred.y());
			double gate = 380.0 + Math.min(1200.0, pred.runSec() * 9.5) + pred.searchExpand();
			double minRange = age <= 6000L ? 280.0 : 650.0;
			if (err < gate && (age < 900L || range > minRange)) {
				return true;
			}
		}
		return false;
	}

	private boolean matchesOutboundLaunch(Vec3 ownPos, double contactBearing, long tick, double se) {
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 0 || age > 15_500L) { // track outbound/search shot up to max fuel life (~310s)
				continue;
			}
			if (age > 6000L && se >= 45.0) {
				continue; // never ignore close loud torpedoes past primary transit window
			}
			// First 6.5s (age < 325): torpedo is ejecting/clearing tube directly ahead within near-field parallax
			if (age < 325L) {
				if (Math.abs(Hydrogen4Math.angleDiff(rec.heading(), contactBearing)) < Math.toRadians(98.0)) {
					return true;
				}
				double brgFromOwnToTarget = Hydrogen4Math.bearing(ownPos.x(), ownPos.y(), rec.targetX(), rec.targetY());
				if (Math.abs(Hydrogen4Math.angleDiff(brgFromOwnToTarget, contactBearing)) < Math.toRadians(76.0)) {
					return true;
				}
			} else if (age < 750L) {
				if (Math.abs(Hydrogen4Math.angleDiff(rec.heading(), contactBearing)) < Math.toRadians(78.0)) {
					return true;
				}
				double brgFromOwnToTarget = Hydrogen4Math.bearing(ownPos.x(), ownPos.y(), rec.targetX(), rec.targetY());
				if (Math.abs(Hydrogen4Math.angleDiff(brgFromOwnToTarget, contactBearing)) < Math.toRadians(64.0)) {
					return true;
				}
			}
			// Predicted outbound / search-zone position along launch -> target line
			OutboundPrediction pred = predictOutbound(rec, age);
			double distOwnToTorp = Hydrogen4Math.dist2D(ownPos.x(), ownPos.y(), pred.x(), pred.y());
			double expectedBrg = Hydrogen4Math.bearing(ownPos.x(), ownPos.y(), pred.x(), pred.y());
			double diff = Math.abs(Hydrogen4Math.angleDiff(expectedBrg, contactBearing));
			double searchAng = Math.atan2(pred.searchExpand(), Math.max(distOwnToTorp, 600.0));
			double tol = Math.toRadians(42.0 + Math.min(34.0, pred.runSec() * 0.60)) + searchAng;
			double minSelfDist = age <= 6000L ? 300.0 : 750.0;
			if (diff < tol && (distOwnToTorp > minSelfDist || age < 950L)) {
				return true;
			}
		}
		return false;
	}

	/**
	 * Estimates cross-track baseline accumulated across passive samples to help decide if an active
	 * snapshot ping is still needed.
	 */
	double recentBearingSpanDegrees() {
		if (bearingHistory.size() < 2) {
			return 0.0;
		}
		BearingSample oldest = bearingHistory.getFirst();
		BearingSample newest = bearingHistory.getLast();
		return Math.abs(Math.toDegrees(Hydrogen4Math.angleDiff(oldest.bearing(), newest.bearing())));
	}

	boolean hasTrack() {
		return hasTrack;
	}

	double estX() {
		return estX;
	}

	double estY() {
		return estY;
	}

	double estZ() {
		return estZ;
	}

	double estHeading() {
		return estHeading;
	}

	double estSpeed() {
		return estSpeed;
	}

	double solutionQuality() {
		return solutionQuality;
	}

	double uncertaintyRadius() {
		return uncertaintyRadius;
	}

	double secondsSinceContact() {
		return secondsSinceContact;
	}

	double secondsSinceActiveFix() {
		return secondsSinceActiveFix;
	}

	double lastBearing() {
		return lastBearing;
	}

	double lastSignalExcess() {
		return lastSignalExcess;
	}

	int consecutiveContactTicks() {
		return consecutiveContactTicks;
	}

	long lastEnemyPingTick() {
		return lastEnemyPingTick;
	}

	int estimatedEnemyHp() {
		return estimatedEnemyHp;
	}

	boolean hasTorpedoThreat() {
		return torpedoThreatActive;
	}

	double threatBearing() {
		return threatBearing;
	}

	double threatBearingRate() {
		return threatBearingRate;
	}

	double threatSe() {
		return threatSe;
	}

	double threatSeSlope() {
		return threatSeSlope;
	}

	double threatActiveRange() {
		return threatActiveRange;
	}

	double threatActiveRangeRate() {
		return threatActiveRangeRate;
	}

	long lastThreatTick() {
		return lastThreatTick;
	}

	long lastThreatActiveTick() {
		return lastThreatActiveTick;
	}

	SonarTrack.Estimate currentEstimate() {
		return sonarTrack.estimate().orElse(null);
	}

	boolean hasConfirmedCloseThreat(long tick) {
		if (Double.isFinite(threatActiveRange) && (tick - lastThreatActiveTick) <= 320L) {
			double closing = Double.isFinite(threatActiveRangeRate) ? Math.max(7.0, -threatActiveRangeRate) : 11.5;
			double est = Math.max(25.0, threatActiveRange - closing * ((tick - lastThreatActiveTick) / 50.0));
			return est <= 135.0;
		}
		return Double.isFinite(unpingedThreatSe) && (tick - lastUnpingedThreatTick) <= 80L
				&& unpingedThreatSe > 47.0 && threatSeSlope > 0.50;
	}

	double threatDepth() {
		return threatDepth;
	}

	/**
	 * Estimates torpedo distance conservatively: trusts active sonar range first, and NEVER mistakes a
	 * 220 dB active ping spike for close range.
	 */
	double estimatedThreatDistance(long tick) {
		if (Double.isFinite(threatActiveRange) && (tick - lastThreatActiveTick) <= 450) {
			double closing = Double.isFinite(threatActiveRangeRate) ? Math.max(5.0, -threatActiveRangeRate) : 14.0;
			double dt = (tick - lastThreatActiveTick) / 50.0;
			return Math.max(25.0, threatActiveRange - closing * dt);
		}
		if (Double.isFinite(unpingedThreatSe) && (tick - lastUnpingedThreatTick) <= 120) {
			if (unpingedThreatSe > 42.0 && threatSeSlope > 0.35) {
				return 280.0;
			}
		}
		return 1500.0;
	}
}
