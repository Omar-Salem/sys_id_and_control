#pragma once

#include <OpenLoopCommandServer.h>
#include <ResultSampleCodec.h>

#include "ExperimentRunner.h"

using WifiCommandServer = OpenLoopCommandServer<
  ExperimentRunner,
  ResultSampleCodec<ExperimentRunner::Sample>>;
