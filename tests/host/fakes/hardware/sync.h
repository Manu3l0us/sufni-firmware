#pragma once
#define __dmb() __atomic_thread_fence(__ATOMIC_SEQ_CST)
