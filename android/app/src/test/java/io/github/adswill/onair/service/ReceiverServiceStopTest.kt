// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.service

import io.github.adswill.onair.data.Phase
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class ReceiverServiceStopTest {
    @Test fun stopWhileIdleEndsTheServiceWithoutLocks() {
        assertTrue(ReceiverService.stopWhileIdle(ReceiverService.ACTION_STOP, Phase.IDLE))
    }

    @Test fun otherCasesKeepRunning() {
        assertFalse(ReceiverService.stopWhileIdle(ReceiverService.ACTION_STOP, Phase.RUNNING))
        assertFalse(ReceiverService.stopWhileIdle(ReceiverService.ACTION_STOP, Phase.STOPPING))
        assertFalse(ReceiverService.stopWhileIdle(null, Phase.IDLE))
    }
}
