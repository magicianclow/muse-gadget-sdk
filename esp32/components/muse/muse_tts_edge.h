/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * A muse_tts.h provider backed by Microsoft Edge's online read-aloud TTS
 * (the unofficial speech.platform.bing.com endpoint the Edge browser
 * uses), speaking Korean with ko-KR-SunHiNeural. If Edge fails before
 * any audio arrives, the same reply is retried through Google
 * Translate's TTS endpoint (tl=ko); if that fails too, the session
 * falls back to silent, reading-paced captions. Both endpoints are
 * unofficial and can stop working at any time.
 */
#pragma once

/* Registers the provider with muse_tts_set_provider(). Call once at
 * startup, before the Muse session starts. */
void muse_tts_edge_register(void);
