package org.sert2521.bunnybots2026.commands

import edu.wpi.first.math.Vector
import edu.wpi.first.math.numbers.N2
import kotlin.math.min

object RateLimiter2d {
    fun rateLimit2d(vectorCurr: Vector<N2>, vectorPrev: Vector<N2>, limit: Double): Vector<N2> {
        val vectorDiff = vectorCurr - vectorPrev
        val limitMultiplier = min(vectorDiff.norm() / limit, 1.0)
        return vectorPrev + vectorDiff * limitMultiplier
    }
}
