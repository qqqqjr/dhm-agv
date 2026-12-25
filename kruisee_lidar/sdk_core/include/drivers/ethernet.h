//
// Copyright (c) 2021 ECOVACS
//
// Use of this source code is governed by a MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT
//

#pragma once

#include <memory>
#include <atomic>
#include <string>

#include "drivers/iworker.h"

class Ethernet : public IWorker {
public:
    static std::unique_ptr<Ethernet> Create(uint16_t listen_port, const std::string &ip, uint16_t port);
    ~Ethernet();

    bool Launch(Handler handler, bool detached) override;
    bool Write(const std::string &cmd) override;

private:
    Ethernet();
    bool Init(uint16_t listen_port);
    void Handle(int fd);

private:
    std::string ip_;
    uint16_t port_;

    int fd_;
    Handler handler_;

    std::atomic<bool> quit_;
    std::atomic<bool> try_to_quit_;
};