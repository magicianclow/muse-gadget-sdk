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
 * A muse_tts.h provider backed by Google Translate's unofficial TTS
 * endpoint (translate_tts, tl=ko). Prototype for boards whose replies
 * arrive as text only: the reply is split into short UTF-8 chunks, each
 * fetched as MP3 over HTTPS on a worker task and handed to the session's
 * existing decoder/speaker path. The endpoint is unofficial and can stop
 * working at any time; any failure before audio arrives falls back to
 * the session's silent, reading-paced captions.
 */
#pragma once

/* Registers the provider with muse_tts_set_provider(). Call once at
 * startup, before the Muse session starts. */
void muse_tts_gtranslate_register(void);
