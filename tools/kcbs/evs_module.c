// SPDX-License-Identifier: GPL-3.0-or-later
// Optional CPython adapter for the user-supplied TS 26.443 floating-point decoder.
// This module runs in the isolated worker, never in the receiver process.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <stdlib.h>
#include "options.h"
#include "prot.h"
#include "cnst.h"

enum { Words = 60, BytesPerWord = 33, Samples = 320 };

// The EVS library expects a frame counter from the embedding application.
long frame;

static PyObject *decode(PyObject *self, PyObject *args)
{
    const char *words, *keep;
    Py_ssize_t size, count;
    (void)self;
    if (!PyArg_ParseTuple(args, "y#y#", &words, &size, &keep, &count)) return NULL;
    if ((count != Words && count != 2 * Words) || size != count * BytesPerWord) {
        PyErr_SetString(PyExc_ValueError, "expected one or two groups of 60 EVS words");
        return NULL;
    }
    for (Py_ssize_t i = 0; i < count; ++i) {
        if (keep[i] != 0 && keep[i] != 1) {
            PyErr_SetString(PyExc_ValueError, "invalid EVS presence flag");
            return NULL;
        }
    }

    const Py_ssize_t first = count - Words;
    if (!keep[first] && !keep[first + 20] && !keep[first + 40]) Py_RETURN_NONE;

    Decoder_State *state = calloc(1, sizeof(*state));
    if (!state) return PyErr_NoMemory();
    state->output_Fs = 16000;
    state->bitstreamformat = G192;
    state->amrwb_rfc4867_flag = -1;
    init_decoder(state);
    reset_indices_dec(state);

    short pcm[Words * Samples];
    float output[L_FRAME48k];
    int valid = 1;
    // The optional first group restores decoder history. Return only the newest group.
    for (frame = 0; frame < count; ++frame) {
        unsigned char data[BytesPerWord];
        for (int j = 0; j < BytesPerWord; ++j)
            data[j] = (unsigned char)words[frame * BytesPerWord + j];
        const int present = keep[frame];
        read_indices_from_djb(state, present ? data : NULL, present ? 264 : 0,
                              0, present ? PRIMARY_13200 : 0, present, 0, 0);
        const int missing = state->codec_mode != MODE1 && state->bfi;
        evs_dec(state, output, missing ? FRAMEMODE_MISSING : FRAMEMODE_NORMAL);
        if (frame >= count - Words) {
            if (present && frame % 4 == 0 && (state->bfi || state->BER_detect)) valid = 0;
            syn_output(output, Samples, pcm + (frame % Words) * Samples);
        }
        if (state->ini_frame < MAX_FRAME_COUNTER) ++state->ini_frame;
    }
    destroy_decoder(state);
    free(state);
    if (!valid) Py_RETURN_NONE;
    return PyBytes_FromStringAndSize((const char *)pcm, sizeof(pcm));
}

static PyMethodDef methods[] = {
    {"decode", decode, METH_VARARGS, "Decode packed EVS words and presence flags to 16 kHz PCM."},
    {NULL, NULL, 0, NULL}
};

static struct PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_kcbs_evs", NULL, -1, methods, NULL, NULL, NULL, NULL
};

PyMODINIT_FUNC PyInit__kcbs_evs(void) { return PyModule_Create(&module); }
