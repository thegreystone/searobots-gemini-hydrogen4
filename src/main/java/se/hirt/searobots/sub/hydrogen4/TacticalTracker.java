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
	private long lastSubContactTick = -100_000L;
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

		// Prune own outbound torpedo records once beyond their active/search life
		ownLaunches.removeIf(r -> tick - r.tick() > expectedMaxActiveTicks(r));

		// 1. Process explosion events first (exact ground truth positions on detonations)
		for (ExplosionEvent ev : input.explosionEvents()) {
			double ex = pos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
			double ey = pos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();
			if (ev.ownTorpedo()) {
				pruneMatchingOwnLaunch(ex, ey, tick);
				if (ev.submarineHit()) {
					estimatedEnemyHp = Math.max(0, estimatedEnemyHp - 500);
					sonarTrack.observePosition(new Vec2(ex, ey), new SonarTrack.Ellipse(45.0, 45.0, 0.0), estHeading,
							estSpeed, 0.90);
					lastActiveFixTick = tick;
					lastSubContactTick = tick;
				}
			}
		}

		// 2. Select best enemy submarine contact (prefer active, then strong SUBMARINE/SURFACE_SHIP,
		//    then tentative UNKNOWN if it doesn't look like a torpedo)
		SonarContact bestSub = pickSubContact(input, pos, tick);
		SonarContact feedToTrack = null;
		if (bestSub != null) {
			consecutiveContactTicks++;
			lastSubContactTick = tick;
			double prevSe = lastSignalExcess;
			lastBearing = bestSub.bearing();
			lastSignalExcess = bestSub.signalExcess();

			// Detect opponent 220 dB active ping (very high SE even at long range or sudden SE spike)
			if (!bestSub.isActive() && (bestSub.signalExcess() >= 52.0
					|| (bestSub.bearingUncertainty() < 0.035 && bestSub.signalExcess() >= 34.0)
					|| (Double.isFinite(prevSe) && bestSub.signalExcess() - prevSe > 18.0))) {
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
				feedToTrack = bestSub;
			} else {
				// Feed passive contacts once active hold window (>4s) passes so TMA continuously tracks bearing/range
				SonarTrack.Estimate curEst = sonarTrack.estimate().orElse(null);
				boolean activeJustHappened = curEst != null && (tick - lastActiveFixTick) <= 200L;
				if (!activeJustHappened || bestSub.range() > 0.0 || bestSub.solutionQuality() >= 0.45) {
					feedToTrack = bestSub;
				}
				if (tick % 25 == 0) {
					bearingHistory.add(new BearingSample(tick, pos.x(), pos.y(), bestSub.bearing(),
							bestSub.signalExcess()));
					if (bearingHistory.size() > 120) {
						bearingHistory.removeFirst();
					}
				}
			}
		} else {
			consecutiveContactTicks = 0;
		}

		SonarTrack.Estimate est = sonarTrack.update(pos, feedToTrack, dt).orElse(null);
		double contactAgeSec = lastSubContactTick >= 0 ? (tick - lastSubContactTick) * dt : Double.POSITIVE_INFINITY;
		if (est != null && est.secondsSinceContact() > CONTACT_EXPIRE_S) {
			sonarTrack.reset();
			est = null;
		}

		if (est != null) {
			hasTrack = true;
			estX = est.x();
			estY = est.y();
			secondsSinceContact = Math.min(est.secondsSinceContact(), contactAgeSec);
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

			// Project estimate onto fresh passive bearing without corrupting range or quality
			if (bestSub != null && !bestSub.isActive() && feedToTrack == null && bestSub.bearingUncertainty() < 0.05) {
				double curDist = Hydrogen4Math.dist2D(pos.x(), pos.y(), estX, estY);
				if (curDist >= 100.0) {
					double projX = pos.x() + Math.sin(bestSub.bearing()) * curDist;
					double projY = pos.y() + Math.cos(bestSub.bearing()) * curDist;
					double blend = bestSub.bearingUncertainty() < 0.02 ? 0.55 : 0.25;
					estX = estX * (1.0 - blend) + projX * blend;
					estY = estY * (1.0 - blend) + projY * blend;
				}
			}

			// Only clamp absurd range blow-ups outside the arena (never override active fixes behind submerged ridges)
			if (secondsSinceActiveFix > 25.0 && !battleArea.contains(estX, estY)) {
				double bearingFromOwn = Hydrogen4Math.bearing(pos.x(), pos.y(), estX, estY);
				double safeDist = Math.min(Hydrogen4Math.dist2D(pos.x(), pos.y(), estX, estY),
						battleArea.extent() * 1.45);
				estX = pos.x() + Math.sin(bearingFromOwn) * safeDist;
				estY = pos.y() + Math.cos(bearingFromOwn) * safeDist;
			}
		} else {
			hasTrack = false;
			secondsSinceContact = contactAgeSec;
			secondsSinceActiveFix = (tick - lastActiveFixTick) * dt;
			solutionQuality = 0.0;
			uncertaintyRadius = 5000.0;
			long lastAnySubTick = Math.max(lastEnemyPingTick, lastSubContactTick);
			if (bestSub == null && (tick - lastAnySubTick) > 2500L) {
				lastBearing = Double.NaN;
			}
		}

		// 3. Process incoming torpedo threats
		updateTorpedoThreat(input, pos, tick, dt, ownNoiseFloor);
	}

	private void pruneMatchingOwnLaunch(double ex, double ey, long tick) {
		OwnLaunchRecord best = null;
		double bestErr = Double.MAX_VALUE;
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 200L) {
				continue;
			}
			OutboundPrediction pred = predictOutbound(rec, age);
			double err = Hydrogen4Math.dist2D(ex, ey, pred.x(), pred.y());
			double maxGate = 1400.0 + pred.searchExpand();
			if (err < maxGate && err < bestErr) {
				bestErr = err;
				best = rec;
			}
		}
		if (best != null) {
			ownLaunches.remove(best);
		} else if (ownLaunches.size() == 1 && (tick - ownLaunches.getFirst().tick()) > 3000L) {
			ownLaunches.removeFirst();
		}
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
			boolean verifiedClearByPings = consecutiveClearDefPings >= 3;
			if ((verifiedClearByPings && tick - lastThreatTick > 3600L) || tick - lastThreatTick > 5200L) {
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

	private static long expectedMaxActiveTicks(OwnLaunchRecord rec) {
		double launchDist = Hydrogen4Math.dist2D(rec.x(), rec.y(), rec.targetX(), rec.targetY());
		return Math.min(11_500L, (long) ((launchDist / 20.5 + 52.0) * 50.0));
	}

	private boolean matchesOutboundActiveTorp(Vec3 ownPos, double bearing, double range, long tick) {
		double tx = ownPos.x() + Math.sin(bearing) * range;
		double ty = ownPos.y() + Math.cos(bearing) * range;
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 0 || age > expectedMaxActiveTicks(rec)) {
				continue;
			}
			if (age < 750L && range < 580.0
					&& Math.abs(Hydrogen4Math.angleDiff(rec.heading(), bearing)) < Math.toRadians(68.0)) {
				return true;
			}
			OutboundPrediction pred = predictOutbound(rec, age);
			double err = Hydrogen4Math.dist2D(tx, ty, pred.x(), pred.y());
			double gate = 420.0 + Math.min(1300.0, pred.runSec() * 10.5) + pred.searchExpand();
			double minRange = age <= 5000L ? 220.0 : 420.0;
			if (err < gate && (age < 900L || range > minRange)) {
				return true;
			}
		}
		return false;
	}

	private boolean matchesOutboundLaunch(Vec3 ownPos, double contactBearing, long tick, double se) {
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 0 || age > expectedMaxActiveTicks(rec)) {
				continue;
			}
			if (age > 6500L && se >= 58.0) {
				continue; // never ignore very loud close/pinging torpedoes late in flight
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
			double minSelfDist = age <= 5500L ? 240.0 : 520.0;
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

	boolean hasUnresolvedMidflightSalvo(long tick, double currentDist, double estEnemySpeed) {
		if (currentDist < 1350.0 && Double.isFinite(estEnemySpeed) && estEnemySpeed < 12.5) {
			// Inside knife-fight range allow up to 3 active torpedoes when chasing non-sprinting target
			int active = 0;
			for (OwnLaunchRecord rec : ownLaunches) {
				long age = tick - rec.tick();
				if (age >= 0 && age <= 2200L) {
					active++;
				}
			}
			return active >= 3;
		}
		int inflight = 0;
		for (OwnLaunchRecord rec : ownLaunches) {
			long age = tick - rec.tick();
			if (age < 0) {
				continue;
			}
			double launchDist = Hydrogen4Math.dist2D(rec.x(), rec.y(), rec.targetX(), rec.targetY());
			long minFlightTicks = (long) (Hydrogen4Math.clamp(launchDist / 25.0 + 5.0, 18.0, 36.0) * 50.0);
			if (age <= minFlightTicks) {
				inflight++;
			}
		}
		return inflight >= 2;
	}

	boolean hasConfirmedCloseThreat(long tick, double closeThresholdM) {
		if (Double.isFinite(threatActiveRange) && (tick - lastThreatActiveTick) <= 360L) {
			double closing = Double.isFinite(threatActiveRangeRate) ? Math.max(6.8, -threatActiveRangeRate) : 11.5;
			double est = Math.max(20.0, threatActiveRange - closing * ((tick - lastThreatActiveTick) / 50.0));
			return est <= closeThresholdM;
		}
		return Double.isFinite(unpingedThreatSe) && (tick - lastUnpingedThreatTick) <= 85L
				&& unpingedThreatSe > 45.0 && threatSeSlope > 0.45;
	}

	boolean hasConfirmedCloseThreat(long tick) {
		return hasConfirmedCloseThreat(tick, 160.0);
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
