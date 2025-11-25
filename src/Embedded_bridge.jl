# file: embedded_bridge.jl
# deps padrão: Sockets, Printf
using Sockets
using Printf

# ===== utilitário de I/O com o binário C++ =====
"""
    cpp_exchange(value::Real; host::AbstractString="127.0.0.1", port::Integer=5555)

Abre uma conexão TCP, envia `value` como texto (linha única) e retorna o Float64
que o servidor C++ respondeu (também em texto). Lança exceção em erro.
"""
function cpp_exchange_x_xref(x::AbstractVector{<:Real},
                             xref::AbstractVector{<:Real};
                             host::AbstractString="127.0.0.1",
                             port::Integer=5555)::Vector{Float64}
    sock = connect(IPv4(host), port)
    try
        # payload: "csv(x)|csv(xref)\n"
        sx   = join(Float64.(x), ",")
        sref = join(Float64.(xref), ",")
        write(sock, sx, '|', sref, '\n')
        flush(sock)

        resp = String(readline(sock)) # "csv(u)"
        isempty(resp) && error("resposta vazia")
        return parse.(Float64, split(resp, ","))
    finally
        close(sock)
    end
end


# ===== controlador "embarcado" via rede (proxy) =====
"""
    mpc_embedded_controller(model, simulation, tunning_params, traj_params, lstate_space, t, x, xref;
                            host="127.0.0.1", port=5555)

Proxy para controlador externo em C++ por TCP. Por enquanto:
1) calcula `u_lqr` idêntico ao `lqr_controller` (retorno da função, para não quebrar a sim);
2) envia um valor escalar simples ao servidor C++ (a norma do erro Δx̃, só para teste);
3) recebe a resposta do C++ e loga com `@printf`.

Quando o seu controlador C++ estiver pronto, você pode:
- substituir o payload (em vez de escalar, mandar um vetor/JSON binário, etc.);
- usar a resposta do C++ para montar `u` e retorná-lo aqui.
"""
function mpc_embedded_controller(
    model::Model, simulation::Simulation,
    tunning_params::MPCTunningParameters,
    traj_params::Trajectory, lstate_space::LinearStateSpace,
    t, x::Vector{Float64}, xref::Vector{Float64};
    host::AbstractString="127.0.0.1", port::Integer=5555
)

    Nh = tunning_params.Nh
    Nx = lstate_space.Nx
    Nu = lstate_space.Nu
    
    # Extract Reference Quaternion
    q_ref = xref[4:7]
    q = x[4:7]

    # Ensure that q and q_ref are in the same hemisphere
    # Avoid "windup" phenomenon caused by 4pi periodicity
    if(q'*q_ref < 0)
        q .= -q
    end
    
    x  = [x[1:3]; q; x[8:13]]
    
    x_r = reduce_x_state(x)

    xref_r = zeros(Nx*Nh)
    
    for i = 1:Nh
        xref_r[((i-1)*Nx + 1):i*Nx] = reduce_x_state(xref[((i-1)*(Nx + 1) + 1):i*(Nx + 1)])
    end

    # 2) Conversa com o C++ enviando x e xref, recebendo u (apenas log)
    #try
    u_cpp = cpp_exchange_x_xref(x_r, xref_r; host=host, port=port)
    @printf("[embedded C++] t=%.3f u_cpp=(%s)\n", t, join(round.(u_cpp, digits=6), ", "))
    #catch e
    #    @printf("[embedded C++] offline (%s) — usando apenas LQR\n", sprint(showerror, e))
    #end
    # 3) Retorna u_lqr (por enquanto, não usa o u_cpp)
    return u_cpp + lstate_space.u_hover
end