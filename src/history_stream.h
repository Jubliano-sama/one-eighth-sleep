#pragma once

#include "recording.h"

// Each HTTP response owns its file cursor and any partially transmitted JSON token.
class HistoryStream {
  public:
    HistoryStream();
    explicit HistoryStream(const SessionReader& saved);
    size_t read(uint8_t* buffer, size_t capacity);

  private:
    SessionReader saved;
    uint64_t first = 0, ambientFirst = 0;
    bool emitted = false;
    size_t count, ambientCount, index = 0;
    enum Phase { Header, Samples, AmbientSamples, Done } phase = Header;
    char token[128];
    size_t offset = 0, length = 0;
    void nextToken();
};
