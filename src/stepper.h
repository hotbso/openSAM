//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2026  Holger Teutsch
//
//    This library is free software; you can redistribute it and/or
//    modify it under the terms of the GNU Lesser General Public
//    License as published by the Free Software Foundation; either
//    version 2.1 of the License, or (at your option) any later version.
//
//    This library is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//    Lesser General Public License for more details.
//
//    You should have received a copy of the GNU Lesser General Public
//    License along with this library; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301
//    USA
//

#pragma once

#include <cassert>
#include <coroutine>
#include <exception>

//
// Stepper class for stepping through some algorithm using coroutines
//
class Stepper {
   public:
    enum StepResult {
        kContinue,      // continue stepping
        kAborted,       // aborted, e.g time limit reached
        kDone           // stepping is complete
    };

    // standard boilerplate for coroutine promise type
    class promise_type {  // promise_type is a mandatory magic name
       public:
        StepResult step_result_{kContinue};
        std::exception_ptr exception_ = nullptr;

        Stepper get_return_object() noexcept {
            return Stepper{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_always initial_suspend() const noexcept { return {}; }
        std::suspend_always final_suspend() const noexcept { return {}; }
        std::suspend_always yield_value(StepResult step_result) noexcept {
            step_result_ = step_result;
            return {};
        }
        void return_void() noexcept {}
        void unhandled_exception() { exception_ = std::current_exception(); }
    };

    explicit Stepper(std::coroutine_handle<promise_type> h) noexcept : handle_(h) {}
    Stepper(const Stepper&) = delete;
    Stepper& operator=(const Stepper&) = delete;
    Stepper(Stepper&& other) noexcept : handle_(other.handle_) { other.handle_ = nullptr; }
    Stepper& operator=(Stepper&& other) noexcept {
        if (this != &other) {
            if (handle_)
                handle_.destroy();
            handle_ = other.handle_;
            other.handle_ = nullptr;
        }
        return *this;
    }

    ~Stepper() {
        if (handle_) {
            handle_.destroy();
        }
    }

   StepResult Step() {
        assert(handle_);
        auto& promise = handle_.promise();
        if (handle_.done())
            return StepResult::kDone;

        promise.exception_ = nullptr;
        handle_.resume();
        if (promise.exception_)
            std::rethrow_exception(promise.exception_);
        return promise.step_result_;
    }

   private:
    std::coroutine_handle<promise_type> handle_;
};
